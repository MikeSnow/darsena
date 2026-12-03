// Servicio en órbita (hito 13): un brazo en un satélite que flota libre captura otro satélite que deriva. Nada
// está anclado, así que al mover el brazo la base se mueve: el momento lineal y el angular del conjunto se
// conservan (no hay fuerzas exteriores). Aquí:
//   - momento angular total respecto al centro de masas del conjunto (sensores de subárbol de MuJoCo);
//   - cámara de navegación: pose de la agarradera del cliente en el marco de la base de servicio, con ruido;
//   - servo cartesiano (como MoveIt Servo): velocidad del efector en el marco de la base → velocidades
//     articulares por mínimos cuadrados amortiguados con el jacobiano del efector (mj_jacSite);
//   - pestillo: se cierra si el efector está a menos de 3 cm de la agarradera, se acerca a menos de 3 cm/s y
//     está alineado (±15°); entonces una restricción soldada une los dos satélites.
import type { Sim } from '../sim';
import type { Rng } from '../rng';
import { cross, dot, mtv, mv, norma, qmul, res, sum, esc, type V3 } from './vec';

export const ARTICULACIONES_BRAZO = ['hombro_giro', 'hombro_elev', 'codo', 'muneca_elev', 'muneca_giro', 'muneca_rot'];
/** Tolerancias del pestillo: distancia [m], velocidad relativa [m/s] y desalineación [rad]. */
export const PESTILLO = { distancia: 0.03, velocidad: 0.03, angulo: (15 * Math.PI) / 180 };

const matQ = (q: ArrayLike<number>) => {
  const [w, x, y, z] = [q[0], q[1], q[2], q[3]];
  return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
};
const col = (R: ArrayLike<number>, c: number): V3 => [R[c], R[3 + c], R[6 + c]];

export interface Pose {
  p: V3;
  /** Matriz de rotación por filas (marco → base). */
  R: number[];
}

export class LabServicio {
  /** Velocidad ordenada al efector, en el marco de la base: lineal [m/s] y angular [rad/s]. */
  velocidad: { v: V3; w: V3 } = { v: [0, 0, 0], w: [0, 0, 0] };
  capturado = false;
  tCaptura = -1;
  /** Consignas articulares (integran la velocidad del servo). */
  private readonly q: number[];
  private readonly dofs: number[];
  private readonly eq: number;
  private siguienteCamara = 0;
  /** Última medida de la cámara de navegación y su instante. */
  ultimaCamara: Pose | null = null;
  stampCamara = -1;

  constructor(
    private readonly sim: Sim,
    private readonly rng: Rng,
  ) {
    const m = sim.model as unknown as { neq: number; name_eqadr: Int32Array; names: Uint8Array };
    this.dofs = ARTICULACIONES_BRAZO.map((j) => sim.joints.get(j)!.dof);
    this.q = ARTICULACIONES_BRAZO.map((j) => sim.joint(j).q);
    // la restricción del pestillo es la única del modelo de servicio
    this.eq = m.neq - 1;
  }

  /** Pose de un site en el marco de la base de servicio. */
  private enBase(site: string): Pose {
    const b = this.sim.bodyPose('servicio');
    const Rb = matQ(b.q);
    const Rs = this.sim.siteMat(site);
    const R = new Array(9).fill(0);
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) for (let k = 0; k < 3; k++) R[3 * r + c] += Rb[3 * k + r] * Rs[3 * k + c];
    return { p: mtv(Rb, res(this.sim.sitePos(site), b.p)), R };
  }

  /** Efector (encoders y cinemática: exacto). */
  get efector(): Pose {
    return this.enBase('garra');
  }

  /** Cámara de navegación a 10 Hz (llamar tras cada paso): agarradera en la base, con 5 mm y 0,5° de ruido. */
  camara(): Pose | null {
    if (this.sim.time + 1e-9 < this.siguienteCamara) return null;
    this.siguienteCamara = this.sim.time + 0.1;
    const v = this.enBase('agarradera');
    const g = () => this.rng.gauss();
    const p = v.p.map((x) => x + 0.005 * g()) as V3;
    // giro pequeño de 0,5° (1σ por eje) sobre la orientación
    const e = [0.0087 * g(), 0.0087 * g(), 0.0087 * g()];
    const dR = [1, -e[2], e[1], e[2], 1, -e[0], -e[1], e[0], 1];
    const R = new Array(9).fill(0);
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) for (let k = 0; k < 3; k++) R[3 * r + c] += v.R[3 * r + k] * dR[3 * k + c];
    this.ultimaCamara = { p, R };
    this.stampCamara = this.sim.time;
    return this.ultimaCamara;
  }

  /** Antes de cada paso: servo cartesiano (mínimos cuadrados amortiguados) → consignas articulares. */
  aplicar() {
    const s = this.sim;
    const dt = s.dt;
    if (!this.capturado) {
      const Rb = matQ(s.bodyPose('servicio').q);
      // velocidad ordenada al mundo; jacobiano del efector respecto a las articulaciones del brazo
      const x = [...mv(Rb, this.velocidad.v), ...mv(Rb, this.velocidad.w)];
      const { jacp, jacr } = s.jacSite('garra');
      const nv = jacp.length / 3;
      const J = [0, 1, 2, 3, 4, 5].map((r) => this.dofs.map((d) => (r < 3 ? jacp[r * nv + d] : jacr[(r - 3) * nv + d])));
      const qd = dls(J, x, 0.05);
      for (let i = 0; i < 6; i++) this.q[i] += Math.max(-0.5, Math.min(0.5, qd[i])) * dt;
    }
    ARTICULACIONES_BRAZO.forEach((j, i) => s.setCtrl(j, this.q[i]));
  }

  /** Cierra el pestillo si está dentro de tolerancia. Devuelve por qué no, o null si ha capturado. */
  capturar(): string | null {
    if (this.capturado) return null;
    const e = this.efector;
    const a = this.enBase('agarradera');
    const d = norma(res(a.p, e.p));
    // velocidad relativa: la de los dos sites en el mundo
    const vrel = norma(res(this.velSite('agarradera'), this.velSite('garra')));
    // alineación: el eje x del efector, contra el eje x de la agarradera (que mira hacia fuera del cliente)
    const ang = Math.acos(Math.max(-1, Math.min(1, -dot(col(e.R, 0), col(a.R, 0)))));
    if (d > PESTILLO.distancia) return `a ${(d * 100).toFixed(1)} cm (máx. ${PESTILLO.distancia * 100})`;
    if (vrel > PESTILLO.velocidad) return `acercándose a ${(vrel * 100).toFixed(1)} cm/s (máx. ${PESTILLO.velocidad * 100})`;
    if (ang > PESTILLO.angulo) return `desalineado ${((ang * 180) / Math.PI).toFixed(1)}° (máx. 15)`;
    // la restricción soldada, con la pose relativa de este instante (eq_data: ancla, posición y cuaternión de
    // body2 en body1, escala del par); sin esto usaría la del modelo inicial y arrastraría al cliente de golpe
    const m = this.sim.model as unknown as { eq_data: Float64Array };
    const b1 = this.sim.bodyPose('efector');
    const b2 = this.sim.bodyPose('cliente');
    const pos = mtv(matQ(b1.q), res(b2.p, b1.p));
    const q1i = [b1.q[0], -b1.q[1], -b1.q[2], -b1.q[3]];
    const q = qmul(q1i, b2.q);
    const paso = m.eq_data.length / (this.sim.model as unknown as { neq: number }).neq;
    m.eq_data.set([0, 0, 0, ...pos, ...q, 1], paso * this.eq);
    (this.sim.data.eq_active as Uint8Array)[this.eq] = 1;
    this.capturado = true;
    this.tCaptura = this.sim.time;
    return null;
  }

  private velSite(site: string): V3 {
    const { jacp } = this.sim.jacSite(site);
    const nv = jacp.length / 3;
    const qv = this.sim.qvel;
    return [0, 1, 2].map((r) => {
      let s = 0;
      for (let k = 0; k < nv; k++) s += jacp[r * nv + k] * qv[k];
      return s;
    }) as V3;
  }

  /** Momento angular total respecto al centro de masas del conjunto [N·m·s] y momento lineal [N·s]. */
  momento(): { L: V3; P: V3 } {
    const s = this.sim;
    const m = s.model as unknown as { body_subtreemass: Float64Array };
    const ms = m.body_subtreemass[s.bodies.get('servicio')!];
    const mc = m.body_subtreemass[s.bodies.get('cliente')!];
    const cs = s.sensor('com_servicio');
    const cc = s.sensor('com_cliente');
    const vs = s.sensor('v_servicio');
    const vc = s.sensor('v_cliente');
    const M = ms + mc;
    const c = esc(sum(esc(cs, ms), esc(cc, mc)), 1 / M);
    const v = esc(sum(esc(vs, ms), esc(vc, mc)), 1 / M);
    const L = sum(
      sum(s.sensor('L_servicio'), esc(cross(res(cs, c), res(vs, v)), ms)),
      sum(s.sensor('L_cliente'), esc(cross(res(cc, c), res(vc, v)), mc)),
    );
    return { L, P: esc(v, M) };
  }
}

/** Mínimos cuadrados amortiguados: q̇ = Jᵀ(JJᵀ + λ²I)⁻¹ẋ (J de 6 × n). */
export function dls(J: number[][], x: number[], lambda: number): number[] {
  const n = J[0].length;
  const A = J.map((ri) => J.map((rj) => ri.reduce((s, v, k) => s + v * rj[k], 0)));
  for (let i = 0; i < 6; i++) A[i][i] += lambda * lambda;
  // A·y = x por Gauss-Jordan
  const M = A.map((r, i) => [...r, x[i]]);
  for (let c = 0; c < 6; c++) {
    let p = c;
    for (let r = c + 1; r < 6; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = 0; r < 6; r++) {
      if (r === c) continue;
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= 6; k++) M[r][k] -= f * M[c][k];
    }
  }
  const y = M.map((r, i) => r[6] / r[i]);
  return Array.from({ length: n }, (_, k) => J.reduce((s, r, i) => s + r[k] * y[i], 0));
}
