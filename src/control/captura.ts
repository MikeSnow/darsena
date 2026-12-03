// Guiado de captura del servicio en órbita (hito 13), el mismo que ejemplos/servicio/capturar.py en ROS 2. Con la
// cámara de navegación (agarradera en el marco de la base) y la pose del efector:
//   1. acercarse a 20 cm delante de la agarradera, alineando el efector con ella;
//   2. aproximación final a 2 cm/s hasta tocarla;
//   3. cerrar el pestillo en cuanto esté dentro de tolerancia.
// Servo cartesiano: v = k·(objetivo − efector) + velocidad estimada de la agarradera (para seguir la deriva),
// limitada; ω = kw·(x̂_efector × (−x̂_agarradera)).
import { cross, esc, norma, res, sum, type V3 } from '../core/espacio/vec';
import type { LabServicio, Pose } from '../core/espacio/servicio';

const col = (R: ArrayLike<number>, c: number): V3 => [R[c], R[3 + c], R[6 + c]];

export class GuiadoCaptura {
  fase: 'acercarse' | 'aproximacion' | 'capturado' = 'acercarse';
  private ultima: { t: number; p: V3 } | null = null;
  private stamp = -1;
  private vAgarradera: V3 = [0, 0, 0];
  private agarradera: Pose | null = null;
  /** Último motivo por el que el pestillo no se ha cerrado. */
  motivo = '';

  paso(lab: LabServicio) {
    const cam = lab.stampCamara > this.stamp ? lab.ultimaCamara : null;
    const t = lab.stampCamara;
    this.stamp = t;
    if (cam) {
      // velocidad de la agarradera en la base, filtrada (la cámara tiene 5 mm de ruido)
      if (this.ultima) {
        const v = esc(res(cam.p, this.ultima.p), 1 / (t - this.ultima.t));
        this.vAgarradera = sum(esc(this.vAgarradera, 0.9), esc(v, 0.1));
      }
      this.ultima = { t, p: cam.p };
      this.agarradera = cam;
    }
    if (this.fase === 'capturado' || !this.agarradera) {
      lab.velocidad = { v: [0, 0, 0], w: [0, 0, 0] };
      return;
    }
    const a = this.agarradera;
    const xa = col(a.R, 0);
    const e = lab.efector;
    const distancia = this.fase === 'acercarse' ? 0.2 : 0;
    const objetivo = sum(a.p, esc(xa, distancia));
    const err = res(objetivo, e.p);
    const vmax = this.fase === 'acercarse' ? 0.1 : 0.02;
    let v = sum(esc(err, 0.6), this.vAgarradera);
    if (norma(v) > vmax) v = esc(v, vmax / norma(v));
    const w = esc(cross(col(e.R, 0), esc(xa, -1)), 0.8);
    lab.velocidad = { v, w };
    if (this.fase === 'acercarse' && norma(err) < 0.02) this.fase = 'aproximacion';
    if (this.fase === 'aproximacion' && norma(res(a.p, e.p)) < 0.04) {
      const r = lab.capturar();
      if (r === null) this.fase = 'capturado';
      else this.motivo = r;
    }
  }
}
