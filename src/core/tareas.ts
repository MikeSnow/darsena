// Tareas de demostración que corren dentro de la simulación (en la página y sin interfaz), declaradas en el
// escenario (EscenarioV2.tarea). Deterministas: todo se planifica con el estado inicial y el tiempo simulado.
//   - «recoger»: un brazo con pinza (UR5e con Robotiq 2F-85) lleva piezas de un punto a otro. La cinemática inversa
//     (mínimos cuadrados amortiguados con el jacobiano del punto de agarre, mj_jacSite) se resuelve al empezar para
//     cada punto de la secuencia (encima, bajar, cerrar, subir, encima del destino, bajar, abrir, subir), con la pinza
//     siempre vertical; luego se interpola en el espacio articular con un perfil suave y lo siguen los servos.
//   - «cola»: varios Crazyflie recorren la misma ruta cerrada (curva de Catmull-Rom por los puntos) uno detrás de
//     otro, separados un tiempo fijo, mirando hacia donde van; tras las vueltas pedidas vuelven a su sitio y aterrizan.
import type { SimRunner } from './runner';
import type { Sim } from './sim';
import type { Tarea } from '../escenarios/escenario';

export interface TareaEnMarcha {
  paso(r: SimRunner): void;
  /** Qué está haciendo (para la página). */
  readonly estado: string;
}

export function crearTarea(t: Tarea, r: SimRunner): TareaEnMarcha {
  return t.tipo === 'recoger' ? new TareaRecoger(t, r.sim) : new TareaCola(t, r);
}

// ------------------------------------------------------------------------------------------------- recoger
const BRAZO = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'];

/** Resuelve A·x = b (n × n, por filas) por eliminación con pivote parcial. */
function resolver(A: number[][], b: number[]): number[] {
  const n = b.length;
  const M = A.map((f, i) => [...f, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let i = c + 1; i < n; i++) if (Math.abs(M[i][c]) > Math.abs(M[p][c])) p = i;
    [M[c], M[p]] = [M[p], M[c]];
    for (let i = c + 1; i < n; i++) {
      const f = M[i][c] / M[c][c];
      for (let k = c; k <= n; k++) M[i][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let s = M[i][n];
    for (let k = i + 1; k < n; k++) s -= M[i][k] * x[k];
    x[i] = s / M[i][i];
  }
  return x;
}

interface Tramo {
  /** Articulaciones al final del tramo y pinza (0 abierta, 255 cerrada). */
  q: number[];
  pinza: number;
  /** Duración [s]. */
  T: number;
  que: string;
}

class TareaRecoger implements TareaEnMarcha {
  private readonly articulaciones: { qpos: number; dof: number; actuador: string; min: number; max: number }[] = [];
  private readonly pinza: string;
  private readonly tramos: Tramo[] = [];
  private t0 = -1;
  private qInicio: number[] = [];
  estado = 'preparando';
  /** Error de posición de la cinemática inversa en cada punto [m] (para los tests). */
  readonly erroresIk: number[] = [];

  constructor(
    t: Extract<Tarea, { tipo: 'recoger' }>,
    private readonly sim: Sim,
  ) {
    const s = sim;
    const m = s.model as unknown as { jnt_range: Float64Array; njnt: number; jnt_qposadr: Int32Array };
    for (const nombre of BRAZO) {
      const n = [...s.joints.keys()].find((k) => k.endsWith(nombre));
      if (!n) throw new Error(`tarea recoger: el brazo no tiene ${nombre}`);
      const j = s.joints.get(n)!;
      let id = 0;
      while (m.jnt_qposadr[id] !== j.qpos) id++;
      const actuador = s.actuadorDe.get(n) ?? n;
      this.articulaciones.push({ qpos: j.qpos, dof: j.dof, actuador, min: m.jnt_range[2 * id], max: m.jnt_range[2 * id + 1] });
    }
    const sitio = [...s.sites.keys()].find((k) => k.endsWith('pinch'));
    const pinza = [...s.actuators.keys()].find((k) => k.endsWith('fingers_actuator'));
    if (!sitio || !pinza) throw new Error('tarea recoger: hace falta una pinza con su punto de agarre («pinch»), como la Robotiq 2F-85');
    this.pinza = pinza;
    // la orientación de la pinza, la de la postura inicial (vertical, hacia abajo); las piezas son de revolución
    const Rdes = Array.from(s.siteMat(sitio));
    const altura = t.alturaPaso ?? 0.12;
    const vel = t.velocidad ?? 1.2; // rad/s de la articulación que más gira
    // abierta del todo (0) la 2F-85 mide 85 mm: entre piezas juntas se abre solo lo justo
    const abierta = t.pinzaAbierta ?? 0;
    const guardado = Float64Array.from(s.qpos);
    let q = this.articulaciones.map((a) => s.qpos[a.qpos]);
    const ir = (p: number[], pinza: number, que: string, lento = 1) => {
      const ant = q;
      q = this.ik(sitio, p, Rdes, q);
      const d = Math.max(...q.map((x, i) => Math.abs(x - ant[i])));
      this.tramos.push({ q, pinza, T: Math.max(0.5, (d / vel) * lento), que });
    };
    const esperar = (pinza: number, T: number, que: string) => this.tramos.push({ q, pinza, T, que });
    t.movimientos.forEach((mv, k) => {
      const n = `pieza ${k + 1} de ${t.movimientos.length}`;
      const arriba = (p: number[]) => [p[0], p[1], p[2] + altura];
      ir(arriba(mv.de), abierta, `${n}: hacia la pieza`);
      ir(mv.de, abierta, `${n}: bajando`, 2);
      esperar(255, 0.7, `${n}: cerrando la pinza`);
      ir(arriba(mv.de), 255, `${n}: subiendo`, 2);
      ir(arriba(mv.a), 255, `${n}: llevándola`);
      ir([mv.a[0], mv.a[1], mv.a[2] + 0.004], 255, `${n}: bajando`, 2);
      esperar(abierta, 0.5, `${n}: soltando`);
      ir(arriba(mv.a), abierta, `${n}: subiendo`, 2);
    });
    // de vuelta al estado inicial (la IK ha tocado qpos)
    s.qpos.set(guardado);
    s.forward();
  }

  /** Cinemática inversa del punto de agarre: posición p y orientación R (por filas), desde q0. */
  private ik(sitio: string, p: number[], R: number[], q0: number[]): number[] {
    const s = this.sim;
    const A = this.articulaciones;
    const q = [...q0];
    let err = Infinity;
    for (let it = 0; it < 300; it++) {
      A.forEach((a, i) => (s.qpos[a.qpos] = q[i]));
      s.forward();
      const x = s.sitePos(sitio);
      const Rc = s.siteMat(sitio);
      const ep = [p[0] - x[0], p[1] - x[1], p[2] - x[2]];
      // error de orientación: ½ Σ columnas actuales × deseadas
      const er = [0, 0, 0];
      for (let c = 0; c < 3; c++) {
        const a = [Rc[c], Rc[3 + c], Rc[6 + c]];
        const b = [R[c], R[3 + c], R[6 + c]];
        er[0] += 0.5 * (a[1] * b[2] - a[2] * b[1]);
        er[1] += 0.5 * (a[2] * b[0] - a[0] * b[2]);
        er[2] += 0.5 * (a[0] * b[1] - a[1] * b[0]);
      }
      err = Math.hypot(...ep);
      if (err < 2e-4 && Math.hypot(...er) < 2e-3) break;
      const { jacp, jacr } = s.jacSite(sitio);
      const nv = jacp.length / 3;
      const J = [0, 1, 2, 3, 4, 5].map((r) => A.map((a) => (r < 3 ? jacp[r * nv + a.dof] : jacr[(r - 3) * nv + a.dof])));
      const e = [...ep, ...er.map((v) => 0.5 * v)];
      // dq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
      const l2 = 1e-4;
      const JJt = J.map((fi, i) => J.map((fj, j) => fi.reduce((acc, v, k) => acc + v * fj[k], 0) + (i === j ? l2 : 0)));
      const y = resolver(JJt, e);
      for (let k = 0; k < 6; k++) {
        let dq = 0;
        for (let r = 0; r < 6; r++) dq += J[r][k] * y[r];
        q[k] = Math.min(A[k].max, Math.max(A[k].min, q[k] + Math.max(-0.3, Math.min(0.3, dq))));
      }
    }
    this.erroresIk.push(err);
    return q;
  }

  paso(r: SimRunner) {
    const s = this.sim;
    if (this.t0 < 0) {
      this.t0 = s.time + 0.3; // un momento quieto al empezar
      this.qInicio = this.articulaciones.map((a) => s.qpos[a.qpos]);
    }
    let t = s.time - this.t0;
    let desde = this.qInicio;
    let pinzaAntes = this.tramos[0]?.pinza ?? 0;
    if (t < 0) return;
    for (const tr of this.tramos) {
      if (t <= tr.T) {
        // perfil suave (coseno): sale y llega con velocidad cero
        const u = 0.5 - 0.5 * Math.cos((Math.PI * t) / tr.T);
        this.articulaciones.forEach((a, i) => s.setCtrl(a.actuador, desde[i] + u * (tr.q[i] - desde[i])));
        s.setCtrl(this.pinza, tr.pinza === pinzaAntes ? tr.pinza : pinzaAntes + Math.min(1, (2 * t) / tr.T) * (tr.pinza - pinzaAntes));
        this.estado = tr.que;
        r.follower.stop();
        return;
      }
      t -= tr.T;
      desde = tr.q;
      pinzaAntes = tr.pinza;
    }
    this.articulaciones.forEach((a, i) => s.setCtrl(a.actuador, desde[i]));
    this.estado = 'hecho';
  }
}

// ------------------------------------------------------------------------------------------------- cola
/** Curva cerrada de Catmull-Rom por los puntos, muestreada, con su longitud acumulada. */
function rutaCerrada(puntos: number[][], porTramo = 24) {
  const n = puntos.length;
  const pts: number[][] = [];
  for (let i = 0; i < n; i++) {
    const [p0, p1, p2, p3] = [puntos[(i - 1 + n) % n], puntos[i], puntos[(i + 1) % n], puntos[(i + 2) % n]];
    for (let k = 0; k < porTramo; k++) {
      const t = k / porTramo;
      const t2 = t * t;
      const t3 = t2 * t;
      pts.push([0, 1, 2].map((c) => 0.5 * (2 * p1[c] + (-p0[c] + p2[c]) * t + (2 * p0[c] - 5 * p1[c] + 4 * p2[c] - p3[c]) * t2 + (-p0[c] + 3 * p1[c] - 3 * p2[c] + p3[c]) * t3)));
    }
  }
  const s = [0];
  for (let i = 1; i <= pts.length; i++) s.push(s[i - 1] + Math.hypot(...[0, 1, 2].map((c) => pts[i % pts.length][c] - pts[i - 1][c])));
  const L = s[pts.length];
  /** Punto y rumbo a la distancia d (módulo la longitud). */
  const en = (d: number) => {
    d = ((d % L) + L) % L;
    let i = 0;
    while (s[i + 1] < d) i++;
    const a = pts[i];
    const b = pts[(i + 1) % pts.length];
    const u = (d - s[i]) / Math.max(1e-9, s[i + 1] - s[i]);
    return { p: [0, 1, 2].map((c) => a[c] + u * (b[c] - a[c])), yaw: Math.atan2(b[1] - a[1], b[0] - a[0]) };
  };
  return { L, en };
}

class TareaCola implements TareaEnMarcha {
  private readonly ruta: ReturnType<typeof rutaCerrada>;
  private readonly v: number;
  private readonly sep: number;
  private readonly vueltas: number;
  private readonly inicio: number[][];
  private readonly DESPEGUE = 4;
  estado = 'despegando';

  constructor(
    t: Extract<Tarea, { tipo: 'cola' }>,
    private readonly r: SimRunner,
  ) {
    if (!r.drones.length) throw new Error('tarea cola: no hay ningún Crazyflie en la escena');
    this.ruta = rutaCerrada(t.ruta);
    this.v = t.velocidad ?? 0.8;
    this.sep = t.separacion ?? 2;
    this.vueltas = t.vueltas ?? Infinity;
    this.inicio = r.drones.map((d) => [...d.verdad.p]);
  }

  paso() {
    const s = this.r.sim;
    const t = s.time;
    const fin = this.DESPEGUE + (this.vueltas * this.ruta.L) / this.v + (this.r.drones.length - 1) * this.sep;
    this.r.drones.forEach((d, i) => {
      // distancia recorrida: el primero va delante; cada uno, `sep` segundos detrás del anterior
      const dist = this.v * (Math.min(t, fin) - this.DESPEGUE - i * this.sep);
      if (t < this.DESPEGUE) {
        // despegue: a su sitio en la cola (en la ruta, detrás del primero)
        const q = this.ruta.en(-this.v * i * this.sep);
        const u = Math.min(1, t / (this.DESPEGUE - 1));
        const p0 = this.inicio[i];
        d.objetivo = { p: [p0[0] + u * (q.p[0] - p0[0]), p0[1] + u * (q.p[1] - p0[1]), Math.max(0.15, p0[2] + u * (q.p[2] - p0[2]))], yaw: q.yaw * u };
        // empieza a moverse con la cola (velocidad de la ruta en el último segundo del despegue)
        if (t > this.DESPEGUE - 1) {
          const h = 0.05;
          const s0 = -this.v * i * this.sep + this.v * (t - this.DESPEGUE);
          const atras = this.ruta.en(s0 - this.v * h).p;
          const delante = this.ruta.en(s0 + this.v * h).p;
          const r = this.ruta.en(s0);
          d.objetivo = { p: r.p, yaw: r.yaw, v: [0, 1, 2].map((c) => (delante[c] - atras[c]) / (2 * h)) };
        }
        this.estado = 'despegando';
      } else if (t < fin + 1) {
        const q = this.ruta.en(dist);
        // velocidad y aceleración de la referencia (diferencias finitas a lo largo de la ruta)
        const h = 0.05;
        const atras = this.ruta.en(dist - this.v * h).p;
        const delante = this.ruta.en(dist + this.v * h).p;
        const enMarcha = t < fin;
        const v = [0, 1, 2].map((c) => (enMarcha ? (delante[c] - atras[c]) / (2 * h) : 0));
        const a = [0, 1, 2].map((c) => (enMarcha ? (delante[c] - 2 * q.p[c] + atras[c]) / (h * h) : 0));
        d.objetivo = { p: q.p, yaw: q.yaw, v, a };
        this.estado = `en cola: vuelta ${Math.min(this.vueltas, Math.floor((this.v * (t - this.DESPEGUE)) / this.ruta.L) + 1)}${Number.isFinite(this.vueltas) ? ` de ${this.vueltas}` : ''}`;
      } else {
        // de vuelta a su sitio y abajo
        const p0 = this.inicio[i];
        const u = Math.min(1, (t - fin - 1) / 4);
        const ultimo = this.ruta.en(this.v * (fin - this.DESPEGUE - i * this.sep));
        d.objetivo = { p: [ultimo.p[0] + u * (p0[0] - ultimo.p[0]), ultimo.p[1] + u * (p0[1] - ultimo.p[1]), t - fin - 1 < 4 ? ultimo.p[2] : Math.max(0.03, ultimo.p[2] - 0.4 * (t - fin - 5))], yaw: d.objetivo.yaw };
        if (t - fin - 5 > (ultimo.p[2] - 0.03) / 0.4 + 1) d.objetivo = { p: d.objetivo.p, yaw: d.objetivo.yaw, v: [0, 0, -0.2] }; // ya en el suelo: empuje hacia abajo
        this.estado = 'aterrizando';
      }
    });
  }
}
