// Grabación y repetición exacta: basta con guardar la escena, la semilla y el mando de cada paso.
// Como la física es determinista, repetir da el mismo estado bit a bit (se comprueba con huellas).
import { Sim } from './sim';

export interface Recording {
  version: 1;
  scene: string;
  seed: number;
  dt: number;
  /** Mando de cada paso (nu valores por paso), aplanado. */
  ctrl: number[];
  nu: number;
  /** Huella del estado cada `every` pasos, para detectar divergencias al repetir. */
  checkpoints: { step: number; hash: string }[];
  every: number;
}

export class Recorder {
  private ctrl: number[] = [];
  private checkpoints: { step: number; hash: string }[] = [];
  private steps = 0;
  constructor(
    private readonly sim: Sim,
    private readonly scene: string,
    private readonly seed: number,
    private readonly every = 500,
  ) {}
  /** Llamar justo antes de cada sim.step(). */
  beforeStep() {
    for (let i = 0; i < this.sim.nu; i++) this.ctrl.push(this.sim.ctrl[i]);
  }
  /** Llamar justo después de cada sim.step(). */
  afterStep() {
    this.steps++;
    if (this.steps % this.every === 0) this.checkpoints.push({ step: this.steps, hash: this.sim.hash() });
  }
  finish(): Recording {
    return { version: 1, scene: this.scene, seed: this.seed, dt: this.sim.dt, ctrl: this.ctrl, nu: this.sim.nu, checkpoints: this.checkpoints, every: this.every };
  }
}

/** Repite una grabación y devuelve el primer paso en que diverge (o null si coincide entera). */
export async function replay(rec: Recording, onStep?: (sim: Sim, step: number) => void): Promise<{ sim: Sim; divergedAt: number | null }> {
  const sim = await Sim.fromXml(rec.scene);
  const steps = rec.ctrl.length / rec.nu;
  let ci = 0;
  for (let k = 0; k < steps; k++) {
    for (let i = 0; i < rec.nu; i++) sim.ctrl[i] = rec.ctrl[k * rec.nu + i];
    sim.step();
    onStep?.(sim, k + 1);
    const cp = rec.checkpoints[ci];
    if (cp && cp.step === k + 1) {
      if (cp.hash !== sim.hash()) return { sim, divergedAt: k + 1 };
      ci++;
    }
  }
  return { sim, divergedAt: null };
}
