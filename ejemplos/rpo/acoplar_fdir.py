"""Hito 7: acoplamiento en la órbita «de verdad» (escena orbita_real) con una válvula que se queda abierta.

El mismo guiado que acoplar.py, más detección, aislamiento y recuperación del fallo (FDIR):
  0. Calibración: los primeros 2 s, con todo cerrado, se mide el sesgo del acelerómetro (el de una IMU MEMS
     ronda los 0,02 m/s² por eje: sin restarlo, el residuo da falsas alarmas).
  1. Detección: el acelerómetro mide la fuerza de las válvulas. Si se aparta de lo que se ha ordenado
     (más de 0,08 m/s² durante 0,5 s; un roce es más corto), hay una válvula que no hace caso.
  2. Aislamiento: la dirección del residuo dice qué pareja de válvulas (±x o ±y) y el signo del giro que
     el giróscopo no explica (descontado el par de la rueda) dice cuál de las dos.
  3. Recuperación: cada válvula tiene una pareja que anula a la vez su fuerza y su par (0↔2, 1↔3, 4↔6,
     5↔7). Se deja la pareja abierta para siempre y se sigue guiando con las demás; en el eje afectado,
     con una sola válvula (la mitad de empuje, y su par lo compensa la rueda).
  4. Aborto seguro: si el propelente baja de la reserva, se cierran todas menos la pareja y se informa.

Entradas:  /caza/pose_cenital, /objetivo/pose_cenital, /caza/imu, /caza/propelente, /acople
Salidas:   /caza/valvulas, /caza/rueda, /darsena/fallo (para inyectar el fallo, en tiempo simulado)

  python3 ejemplos/rpo/acoplar_fdir.py ["en 12 valvula 5 abierta"] [límite en s]
Sale con 0 si acopla o aborta de forma segura (con propelente y sin chocar), y con 1 si no.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, String, UInt16

SONDA, PUERTO, ESPERA, V_FINAL = 0.116, 0.095, 0.12, 0.02
EMPUJE, MASA, IZ = 0.2, 1.4, 0.0045  # N por válvula; masa e inercia en z del caza (aproximadas)
# válvulas: (fuerza x, fuerza y) en el cuerpo y signo del par en z (api-rpo.md)
VALVULAS = [(-1, 0, 1), (-1, 0, -1), (1, 0, -1), (1, 0, 1), (0, -1, -1), (0, -1, 1), (0, 1, 1), (0, 1, -1)]
PAREJA = {0: 2, 2: 0, 1: 3, 3: 1, 4: 6, 6: 4, 5: 7, 7: 5}
RESERVA = 0.03  # kg de propelente por debajo de los cuales se aborta


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


class AcopleFdir(Node):
    def __init__(self, fallo):
        super().__init__('darsena_acople_fdir', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.caza = self.obj = None
        self.prev = None
        self.vel = (0.0, 0.0)
        self.w = 0.0
        self.fase = 1
        self.acoplado = False
        self.t_fase2 = None
        self.mascara_ordenada = 0
        self.par_rueda = 0.0
        # historial de órdenes (instante simulado, máscara, par de la rueda): cada medida de la IMU se compara con la
        # orden que estaba en vigor cuando se tomó, no con la última (la IMU se procesa con algo de retraso)
        self.ordenes = [(0.0, 0, 0.0)]
        self.propelente = None
        # FDIR
        self.res = [0.0, 0.0]  # residuo de aceleración filtrado (cuerpo)
        self.res_alfa = 0.0  # residuo de aceleración angular filtrado
        self.calib = []  # medidas del acelerómetro con todo cerrado
        self.sesgo = None
        self.t0 = None
        self.w_prev = None
        self.t_residuo = None
        self.atascada = None
        self.abortado = False
        self.fallo = fallo
        self.fallo_enviado = False
        self.create_subscription(PoseStamped, '/caza/pose_cenital', self.pose_caza, 10)
        self.create_subscription(PoseStamped, '/objetivo/pose_cenital', lambda m: setattr(self, 'obj', m), 10)
        self.create_subscription(Imu, '/caza/imu', self.imu, 50)
        self.create_subscription(Float32, '/caza/propelente', lambda m: setattr(self, 'propelente', m.data), 10)
        self.create_subscription(Bool, '/acople', self.al_acoplar, 10)
        self.valv = self.create_publisher(UInt16, '/caza/valvulas', 10)
        self.rueda = self.create_publisher(Float32, '/caza/rueda', 10)
        self.pub_fallo = self.create_publisher(String, '/darsena/fallo', 10)
        self.create_timer(0.05, self.control)

    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose_caza(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        x, y = m.pose.position.x, m.pose.position.y
        if self.prev and t > self.prev[0]:
            dt = t - self.prev[0]
            a = 0.3
            self.vel = ((1 - a) * self.vel[0] + a * (x - self.prev[1]) / dt, (1 - a) * self.vel[1] + a * (y - self.prev[2]) / dt)
        self.prev = (t, x, y)
        self.caza = m

    def al_acoplar(self, m):
        # solo vale en la aproximación final: un /acople que llegue antes (p. ej. de una simulación anterior)
        # no cuadra con el estado del guiado y se ignora
        if m.data and not self.acoplado and self.fase == 2:
            self.acoplado = True
            self.get_logger().info(f'¡ACOPLADO! (propelente {self.propelente:.3f} kg)')

    def imu(self, m: Imu):
        """Detección y aislamiento: compara lo medido con lo que deberían dar las válvulas ordenadas."""
        self.w = m.angular_velocity.z
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.t0 = self.t0 if self.t0 is not None else t
        if self.sesgo is None:
            if t - self.t0 < 2.0:
                self.calib.append((m.linear_acceleration.x, m.linear_acceleration.y))
                return
            n = len(self.calib)
            self.sesgo = (sum(c[0] for c in self.calib) / n, sum(c[1] for c in self.calib) / n)
            self.get_logger().info(f'calibrado: sesgo del acelerómetro ({self.sesgo[0]:.4f}, {self.sesgo[1]:.4f}) m/s²; FDIR armado')
        if self.atascada is not None:
            return
        # la orden en vigor en el instante de la medida; cerca de un cambio (±40 ms) no se sabe cuál actuaba: se salta
        vigente = None
        for k, (to, mo, po) in enumerate(self.ordenes):
            if to <= t:
                vigente = (mo, po)
                siguiente = self.ordenes[k + 1][0] if k + 1 < len(self.ordenes) else None
                inicio = to
        if vigente is None or t - inicio < 0.04 or (siguiente is not None and siguiente - t < 0.04):
            return
        while len(self.ordenes) > 2 and self.ordenes[1][0] < t - 1.0:
            self.ordenes.pop(0)
        mascara, par = vigente
        fx = sum(VALVULAS[i][0] for i in range(8) if mascara >> i & 1) * EMPUJE / MASA
        fy = sum(VALVULAS[i][1] for i in range(8) if mascara >> i & 1) * EMPUJE / MASA
        tz = sum(VALVULAS[i][2] for i in range(8) if mascara >> i & 1) * EMPUJE * 0.07 - par
        a = 0.05  # filtro de ~0,1 s a 200 Hz
        self.res[0] = (1 - a) * self.res[0] + a * (m.linear_acceleration.x - self.sesgo[0] - fx)
        self.res[1] = (1 - a) * self.res[1] + a * (m.linear_acceleration.y - self.sesgo[1] - fy)
        if self.w_prev is not None and 0 < t - self.w_prev[0] < 0.02:
            alfa = (self.w - self.w_prev[1]) / (t - self.w_prev[0])
            self.res_alfa = (1 - a) * self.res_alfa + a * (alfa - tz / IZ)
        self.w_prev = (t, self.w)
        if math.hypot(*self.res) > 0.08:
            if self.t_residuo is None and self.caza is not None and self.obj is not None:
                d = math.hypot(self.caza.pose.position.x - self.obj.pose.position.x, self.caza.pose.position.y - self.obj.pose.position.y)
                self.get_logger().info(f'residuo {self.res[0]:.3f}, {self.res[1]:.3f} m/s² a {d:.2f} m del objetivo', throttle_duration_sec=1.0)
            self.t_residuo = self.t_residuo or self.t()
            if self.t() - self.t_residuo > 0.5:  # persistente: un roce con el objetivo es un impulso corto
                self.aislar()
        else:
            self.t_residuo = None

    def aislar(self):
        ex, ey = self.res
        signo_par = 1 if self.res_alfa > 0 else -1
        candidatas = [i for i, (vx, vy, tz) in enumerate(VALVULAS) if (abs(ex) > abs(ey) and vx == (1 if ex > 0 else -1)) or (abs(ey) >= abs(ex) and vy == (1 if ey > 0 else -1))]
        elegida = [i for i in candidatas if VALVULAS[i][2] == signo_par]
        if len(elegida) != 1:
            self.get_logger().error(f'FDIR: no se puede aislar (residuo {ex:.3f}, {ey:.3f}, α {self.res_alfa:.2f}): aborto')
            self.abortado = True
            return
        self.atascada = elegida[0]
        self.get_logger().warn(f'FDIR: válvula {self.atascada} atascada abierta (residuo {ex:.3f}, {ey:.3f} m/s², α {self.res_alfa:.2f} rad/s²); '
                               f'se abre su pareja, la {PAREJA[self.atascada]}, y se sigue sin ellas')

    def mascara(self, fx, fy, umbral=0.03):
        """
        Reparto por signos con las válvulas sanas y sin par (para no saturar la rueda): entre todas las combinaciones
        de válvulas sanas cuyo par es nulo, la que mejor da el signo pedido en cada eje (y si un eje no se pide, la
        que no empuja en él). Sin fallos sale el reparto de siempre (dos válvulas por eje). La pareja de la
        atascada va siempre abierta: anula su fuerza y su par.
        """
        excluidas = set() if self.atascada is None else {self.atascada, PAREJA[self.atascada]}
        fija = 0 if self.atascada is None else 1 << PAREJA[self.atascada]
        sx = 0 if abs(fx) <= umbral else (1 if fx > 0 else -1)
        sy = 0 if abs(fy) <= umbral else (1 if fy > 0 else -1)
        if sx == 0 and sy == 0:
            return fija
        libres = [i for i in range(8) if i not in excluidas]
        mejor, nota_mejor = 0, -1e9
        for c in range(1 << len(libres)):
            sel = [libres[k] for k in range(len(libres)) if c >> k & 1]
            if sum(VALVULAS[i][2] for i in sel) != 0:
                continue  # con par: descartada
            gx = sum(VALVULAS[i][0] for i in sel)
            gy = sum(VALVULAS[i][1] for i in sel)
            nota = (sx * gx if sx else -abs(gx)) + (sy * gy if sy else -abs(gy)) - 0.01 * len(sel)
            # que empuje en el sentido pedido en cada eje que se pide
            if (sx and sx * gx <= 0) or (sy and sy * gy <= 0):
                continue
            if nota > nota_mejor:
                mejor, nota_mejor = sum(1 << i for i in sel), nota
        return mejor | fija

    def mandar(self, mascara, par):
        # el par de la rueda cambia en cada paso: solo abre entrada nueva un cambio de válvulas
        if mascara != self.ordenes[-1][1]:
            self.ordenes.append((self.t(), mascara, par))
        else:
            self.ordenes[-1] = (self.ordenes[-1][0], mascara, par)
        self.mascara_ordenada = mascara
        self.par_rueda = par
        self.valv.publish(UInt16(data=mascara))
        self.rueda.publish(Float32(data=par))

    def control(self):
        if not self.fallo_enviado and self.fallo:
            self.pub_fallo.publish(String(data=self.fallo))
            self.fallo_enviado = True
            self.get_logger().info(f'fallo programado: {self.fallo}')
        if self.caza is None or self.obj is None:
            return
        if self.sesgo is None:  # calibrando: todo cerrado
            self.mandar(0, 0.0)
            return
        pareja = 0 if self.atascada is None else 1 << PAREJA[self.atascada]
        if self.acoplado or self.abortado:
            self.mandar(pareja, 0.0)
            return
        if self.propelente is not None and self.propelente < RESERVA:
            self.get_logger().error(f'propelente {self.propelente:.3f} kg < reserva: aborto')
            self.abortado = True
            return
        cx, cy, cpsi = self.caza.pose.position.x, self.caza.pose.position.y, yaw(self.caza.pose.orientation)
        ox, oy, opsi = self.obj.pose.position.x, self.obj.pose.position.y, yaw(self.obj.pose.orientation)
        ax, ay = math.cos(opsi), math.sin(opsi)
        px, py = ox + PUERTO * ax, oy + PUERTO * ay
        d = ESPERA if self.fase == 1 else max(-0.02, ESPERA - V_FINAL * (self.t() - self.t_fase2))
        dx, dy = px + (SONDA + d) * ax - cx, py + (SONDA + d) * ay - cy
        vdx, vdy = (-V_FINAL * ax, -V_FINAL * ay) if self.fase == 2 else (0.0, 0.0)
        kp, kd = 4.0, 6.0
        fx_w = kp * dx + kd * (vdx - self.vel[0])
        fy_w = kp * dy + kd * (vdy - self.vel[1])
        c, s = math.cos(cpsi), math.sin(cpsi)
        fx, fy = c * fx_w + s * fy_w, -s * fx_w + c * fy_w
        e = angulo(cpsi - (opsi + math.pi))
        par_cuerpo = -(0.03 * e + 0.02 * self.w)
        if self.atascada is not None:
            self.get_logger().info(f'fase {self.fase}: dx {dx:+.3f} dy {dy:+.3f} m · rumbo {e:+.3f} rad · v ({self.vel[0]:+.3f}, {self.vel[1]:+.3f}) · f ({fx:+.2f}, {fy:+.2f})', throttle_duration_sec=5.0)
        mascara = self.mascara(fx, fy)
        # par conocido de las válvulas abiertas (incluida la atascada): la rueda lo compensa por anticipado, así el
        # rumbo no tiene que desviarse para equilibrarlo (con una válvula suelta son 0,014 N·m)
        abiertas = mascara | (0 if self.atascada is None else 1 << self.atascada)
        par_valvulas = sum(VALVULAS[i][2] for i in range(8) if abiertas >> i & 1) * EMPUJE * 0.07
        self.mandar(mascara, -par_cuerpo + par_valvulas)
        if self.fase == 1 and math.hypot(dx, dy) < 0.01 and math.hypot(*self.vel) < 0.01 and abs(e) < 0.05:
            self.fase = 2
            self.t_fase2 = self.t()
            self.get_logger().info('en el punto de espera: aproximación final')


def main():
    fallo = sys.argv[1] if len(sys.argv) > 1 else 'en 12 valvula 5 abierta'
    limite = float(sys.argv[2]) if len(sys.argv) > 2 else 300.0
    rclpy.init()
    n = AcopleFdir(fallo)
    t0 = time.time()
    while rclpy.ok() and not (n.acoplado or n.abortado) and time.time() - t0 < limite:
        rclpy.spin_once(n, timeout_sec=0.05)
    for _ in range(20):
        rclpy.spin_once(n, timeout_sec=0.05)
    prop = f'{n.propelente:.3f} kg' if n.propelente is not None else '?'
    if n.acoplado:
        print(f'✓ acoplado con la válvula {n.atascada} atascada (pareja {PAREJA.get(n.atascada)}) en {time.time() - t0:.1f} s; propelente {prop}', flush=True)
    elif n.abortado:
        print(f'✓ aborto seguro (válvula {n.atascada}); propelente {prop}', flush=True)
    else:
        print(f'✗ ni acoplado ni abortado en {time.time() - t0:.1f} s; propelente {prop}', flush=True)
    rclpy.shutdown()
    sys.exit(0 if n.acoplado or n.abortado else 1)


if __name__ == '__main__':
    main()
