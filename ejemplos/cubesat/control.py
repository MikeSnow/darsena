"""Software de vuelo del CubeSat 3U en ROS 2 (hito 13): detumbling solo con magnetopares y apuntado al Sol con
las ruedas de reacción. Es el mismo algoritmo que src/control/cubesat.ts:

- sesgo del giróscopo estimado con la actitud por TRIAD (Sol medido y campo medido frente a sus referencias a
  bordo, /cubesat/ref_sol y /cubesat/ref_campo) en ventanas de 5 s;
- detumbling «B-cross»: m = k·(ω × B)/|B|² (A·m², saturado a ±0,2) en /cubesat/magnetopar;
- cuando el giro baja de 0,05°/s, apuntado al Sol: par = Kp·(ẑ × ŝ) − Kd·ω, a las ruedas (/cubesat/ruedas, el
  contrario) con el sensor solar fino o, si no lo ve, con el grueso.

Corre con Dársena en lockstep a 1 s (cada segundo simulado espera la orden): unas 2 órbitas en un par de minutos.
  python3 ejemplos/cubesat/control.py [--hasta 11400]
Sale con 0 si acaba con el giro frenado (< 0,1°/s) y +z a menos de 5° del Sol.
"""
import argparse
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, MagneticField

DIPOLO_MAX = 0.2
PAR_RUEDA_MAX = 0.002
K, KP, KD, N = 5e-5, 4e-4, 6e-3, 5


def unit(v):
    return v / np.linalg.norm(v)


def triad(sb, bb, si, bi):
    def base(s, b):
        t1 = unit(s)
        t2 = unit(np.cross(t1, b))
        return np.column_stack([t1, t2, np.cross(t1, t2)])
    return base(si, bi) @ base(sb, bb).T


def velocidad_entre(R0, R1, T):
    M = R0.T @ R1
    th = math.acos(max(-1.0, min(1.0, (np.trace(M) - 1) / 2)))
    v = np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]])
    return v * (0.5 if th < 1e-6 else th / (2 * math.sin(th))) / T


class Vuelo(Node):
    def __init__(self, hasta):
        super().__init__('cubesat_vuelo', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.hasta = hasta
        self.w = self.b = self.sol = self.grueso = None
        self.t_sol = -1.0
        self.ref_sol = self.ref_campo = None
        self.sesgo = np.zeros(3)
        self.n = 0
        self.ventana = []
        self.modo = 'detumbling'
        self.siguiente = 1.0
        self.t_cambio = None
        self.fin = None
        q = qos_profile_sensor_data
        self.create_subscription(Imu, '/cubesat/imu', lambda m: setattr(self, 'w', np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])), q)
        self.create_subscription(MagneticField, '/cubesat/mag', lambda m: setattr(self, 'b', np.array([m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z])), q)
        self.create_subscription(Vector3Stamped, '/cubesat/sol', self.cb_sol, q)
        self.create_subscription(Vector3Stamped, '/cubesat/sol_grueso', lambda m: setattr(self, 'grueso', np.array([m.vector.x, m.vector.y, m.vector.z])), q)
        self.create_subscription(Vector3Stamped, '/cubesat/ref_sol', lambda m: setattr(self, 'ref_sol', np.array([m.vector.x, m.vector.y, m.vector.z])), q)
        self.create_subscription(Vector3Stamped, '/cubesat/ref_campo', lambda m: setattr(self, 'ref_campo', np.array([m.vector.x, m.vector.y, m.vector.z])), q)
        self.create_subscription(Clock, '/clock', self.reloj, 10)
        self.pub_m = self.create_publisher(Vector3, '/cubesat/magnetopar', 10)
        self.pub_r = self.create_publisher(Vector3, '/cubesat/ruedas', 10)

    def cb_sol(self, m):
        self.sol = np.array([m.vector.x, m.vector.y, m.vector.z])
        self.t_sol = m.header.stamp.sec + m.header.stamp.nanosec / 1e9

    def reloj(self, m):
        t = m.clock.sec + m.clock.nanosec / 1e9
        # un paso de control por segundo simulado (Dársena espera la orden en lockstep)
        if t + 1e-6 < self.siguiente or self.w is None or self.b is None:
            return
        self.siguiente = math.floor(t + 1e-6) + 1.0
        # la última medida del Sol si es de este periodo (los topics no llegan ordenados entre sí: /clock puede
        # adelantarse a la medida del mismo instante)
        sol = self.sol if t - self.t_sol < 1.05 else None
        self.estimar_sesgo(sol)
        w = self.w - self.sesgo
        if self.modo == 'detumbling' and self.n > 100 and np.linalg.norm(w) < math.radians(0.05):
            self.modo, self.t_cambio = 'sol', t
            self.get_logger().info(f'giro frenado en t = {t:.0f} s ({math.degrees(np.linalg.norm(w)):.3f}°/s): a por el Sol')
        mag, ruedas = np.zeros(3), np.zeros(3)
        if self.modo == 'detumbling':
            mag = np.clip(K * np.cross(w, self.b) / (self.b @ self.b), -DIPOLO_MAX, DIPOLO_MAX)
        else:
            s = sol if sol is not None else self.grueso
            e = np.cross([0, 0, 1], s) if s is not None else np.zeros(3)
            if s is not None and s[2] < -0.9 and np.linalg.norm(e) < 0.3:
                e = np.array([1.0, 0, 0])
            ruedas = -np.clip(KP * e - KD * w, -PAR_RUEDA_MAX, PAR_RUEDA_MAX)
        self.pub_m.publish(Vector3(x=float(mag[0]), y=float(mag[1]), z=float(mag[2])))
        self.pub_r.publish(Vector3(x=float(ruedas[0]), y=float(ruedas[1]), z=float(ruedas[2])))
        if int(t) % 600 == 0:
            err = math.degrees(math.acos(max(-1, min(1, sol[2])))) if sol is not None else float('nan')
            print(f't = {t:6.0f} s · {self.modo} · giro {math.degrees(np.linalg.norm(w)):.3f}°/s · Sol a {err:.1f}°', flush=True)
        if t >= self.hasta:
            err = math.degrees(math.acos(max(-1, min(1, sol[2])))) if sol is not None else 180.0
            self.fin = (math.degrees(np.linalg.norm(w)), err)

    def estimar_sesgo(self, sol):
        R = triad(sol, self.b, self.ref_sol, self.ref_campo) if sol is not None and self.ref_sol is not None else None
        self.ventana.append((R, self.w.copy()))
        self.ventana = self.ventana[-(N + 1):]
        if len(self.ventana) < N + 1 or any(x[0] is None for x in self.ventana):
            return
        w_att = velocidad_entre(self.ventana[0][0], self.ventana[N][0], N)
        ws = [x[1] for x in self.ventana]
        w_g = (sum(ws[1:-1]) + (ws[0] + ws[-1]) / 2) / N
        self.n += 1
        alfa = max(1 / self.n, 0.01)
        self.sesgo += alfa * (w_g - w_att - self.sesgo)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hasta', type=float, default=11400)
    a = ap.parse_args()
    rclpy.init()
    n = Vuelo(a.hasta)
    while rclpy.ok() and n.fin is None:
        rclpy.spin_once(n, timeout_sec=1.0)
    giro, err = n.fin
    ok = n.t_cambio is not None and err < 5
    print(f"{'✓' if ok else '✗'} CubeSat: giro frenado en t = {n.t_cambio} s; al final, giro {giro:.3f}°/s y +z a {err:.2f}° del Sol (sesgo estimado {np.degrees(n.sesgo).round(3)} °/s)", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
