// Inspección de un satélite cooperativo (hito 13), la misma que ejemplos/rpo/inspeccion.py en ROS 2: el caza,
// parado en la V-bar a una distancia D detrás del objetivo, entra en una órbita relativa natural (NMC) alrededor
// de él: la elipse 2:1 de Clohessy-Wiltshire centrada en el objetivo,
//   x(t) = −a·sen(nt),  y(t) = −2a·cos(nt),  a = D/2
// que pide, en cada punto (x, y) de LVLH, la velocidad ẋ = n·y/2, ẏ = −2n·x (sin deriva y con el centro en el
// objetivo). Entra con un impulso de mm/s y, cada 1/8 de órbita, corrige la diferencia entre esa velocidad y la
// medida (con la cámara, en una ventana de 30 s): en LEO el arrastre diferencial, J2 y el gradiente de gravedad
// la deforman en una sola vuelta. La rueda de reacción mantiene la cámara del morro (+x del caza) apuntando al
// objetivo (PD a 1 Hz).
import type { SimRunner } from '../core/runner';
import { N_LEO } from '../core/rpo';

const rumbo = (q: ArrayLike<number>) => Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
const angulo = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

export class GuiadoInspeccion {
  /** Δv total de las correcciones [m/s] y cuántas. */
  dv = 0;
  correcciones = 0;
  /** Ángulo recorrido alrededor del objetivo (desenrollado) [rad], distancias y errores de apuntado. */
  recorrido = 0;
  dMin = Infinity;
  dMax = 0;
  apuntadas = 0;
  medidas = 0;
  private marcacionAnterior: number | null = null;
  private historia: { t: number; x: number; y: number }[] = [];
  private siguiente = 0;

  constructor(
    private readonly n = N_LEO,
    /** Cada cuánto se corrige la elipse [s] (1/8 de órbita). */
    private readonly cada = Math.PI / 4 / N_LEO,
  ) {}

  /** Un paso de 1 s. */
  paso(r: SimRunner) {
    const lab = r.lab!;
    const caza = r.ultimas.get('/caza/pose_cenital');
    const obj = r.ultimas.get('/objetivo/pose_cenital');
    if (caza?.tipo !== 'pose' || obj?.tipo !== 'pose' || !caza.p || !obj.p) return;
    const t = r.sim.time;
    const [x, y] = [caza.p[0] - obj.p[0], caza.p[1] - obj.p[1]];
    this.historia = [...this.historia.filter((h) => t - h.t <= 30), { t, x, y }];
    const psi = rumbo(caza.q!);
    if (t >= this.siguiente) {
      // velocidad medida (recta en la ventana; al principio, parado) y la de la elipse en este punto
      const h0 = this.historia[0];
      const v = t - h0.t > 10 ? [(x - h0.x) / (t - h0.t), (y - h0.y) / (t - h0.t)] : [0, 0];
      const dv = [(this.n * y) / 2 - v[0], -2 * this.n * x - v[1]];
      lab.impulso([Math.cos(psi) * dv[0] + Math.sin(psi) * dv[1], -Math.sin(psi) * dv[0] + Math.cos(psi) * dv[1], 0]);
      this.dv += Math.hypot(dv[0], dv[1]);
      this.correcciones++;
      this.siguiente = t + this.cada;
    }
    // apuntar el morro al objetivo con la rueda (gira al revés que el cuerpo): PD para un lazo de 1 Hz
    const deseado = Math.atan2(-y, -x);
    const e = angulo(psi - deseado);
    const w = r.ultimasImu.get('/caza/imu')?.gyro[2] ?? 0;
    lab.rueda = 4e-4 * e + 2.5e-3 * w;
    // cobertura: marcación del caza vista desde el objetivo
    const m = Math.atan2(y, x);
    if (this.marcacionAnterior !== null) this.recorrido += angulo(m - this.marcacionAnterior);
    this.marcacionAnterior = m;
    const d = Math.hypot(x, y);
    this.dMin = Math.min(this.dMin, d);
    this.dMax = Math.max(this.dMax, d);
    if (t > 120) {
      this.medidas++;
      if (Math.abs(e) < (10 * Math.PI) / 180) this.apuntadas++;
    }
  }
}
