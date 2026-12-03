// Guiado de acople (hito 8): el mismo que ejemplos/rpo/acoplar.py, en TypeScript, para las campañas Monte Carlo
// sin ROS. Trabaja solo con medidas (cámara cenital con ruido y retardo, giróscopo), no con la verdad.
//   fase 1: ir al punto de espera, 12 cm delante del puerto, apuntando a él (PD con válvulas todo/nada; el rumbo,
//           con la rueda de reacción);
//   fase 2: aproximación final por el eje del puerto a 2 cm/s hasta que la sonda entra.
import { valvulasPara } from '../core/rpo';
import type { SimRunner } from '../core/runner';

const SONDA = 0.116;
const PUERTO = 0.095;
const ESPERA = 0.12;
const V_FINAL = 0.02;
/** Frecuencia del guiado [Hz] (la de acoplar.py). */
export const HZ_GUIADO = 20;

const rumbo = (q: ArrayLike<number>) => Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
const angulo = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

export class GuiadoAcople {
  fase: 1 | 2 = 1;
  /** `prefijo`: el caza que lleva ('' si solo hay uno; 'a' o 'b' en orbita_dos). */
  constructor(readonly prefijo = '') {}
  private tFase2 = 0;
  private prev: { t: number; x: number; y: number } | null = null;
  private vel = [0, 0];

  /** Un paso del guiado con las últimas medidas del runner: ordena válvulas y rueda. */
  paso(r: SimRunner) {
    const ns = this.prefijo ? `/${this.prefijo}` : '';
    const caza = r.ultimas.get(`${ns}/caza/pose_cenital`);
    const obj = r.ultimas.get(`${ns}/objetivo/pose_cenital`);
    const lab = r.labs.find((l) => l.prefijo === this.prefijo)!;
    if (!caza || !obj || caza.tipo !== 'pose' || obj.tipo !== 'pose') return;
    const t = r.sim.time;
    // velocidad por diferencias de la pose (filtrada: la cámara tiene ruido)
    const [x, y] = caza.p!;
    if (this.prev && caza.stamp > this.prev.t) {
      const dt = caza.stamp - this.prev.t;
      const a = 0.3;
      this.vel = [(1 - a) * this.vel[0] + (a * (x - this.prev.x)) / dt, (1 - a) * this.vel[1] + (a * (y - this.prev.y)) / dt];
    }
    if (!this.prev || caza.stamp > this.prev.t) this.prev = { t: caza.stamp, x, y };
    const cpsi = rumbo(caza.q!);
    const [ox, oy] = obj.p!;
    const opsi = rumbo(obj.q!);
    const ax = Math.cos(opsi);
    const ay = Math.sin(opsi);
    const px = ox + PUERTO * ax;
    const py = oy + PUERTO * ay;
    const d = this.fase === 1 ? ESPERA : Math.max(-0.02, ESPERA - V_FINAL * (t - this.tFase2));
    const dx = px + (SONDA + d) * ax - x;
    const dy = py + (SONDA + d) * ay - y;
    const [vdx, vdy] = this.fase === 2 ? [-V_FINAL * ax, -V_FINAL * ay] : [0, 0];
    const fxw = 4 * dx + 6 * (vdx - this.vel[0]);
    const fyw = 4 * dy + 6 * (vdy - this.vel[1]);
    const c = Math.cos(cpsi);
    const s = Math.sin(cpsi);
    const fx = c * fxw + s * fyw;
    const fy = -s * fxw + c * fyw;
    lab.ordenar(valvulasPara(fx, fy, 0, 0.03), true);
    const w = r.ultimasImu.get(`${ns}/caza/imu`)?.gyro[2] ?? 0;
    const e = angulo(cpsi - (opsi + Math.PI));
    lab.rueda = 0.03 * e + 0.02 * w; // la rueda gira al revés que el cuerpo
    if (this.fase === 1 && Math.hypot(dx, dy) < 0.01 && Math.hypot(this.vel[0], this.vel[1]) < 0.01 && Math.abs(e) < 0.05) {
      this.fase = 2;
      this.tFase2 = t;
    }
  }
}
