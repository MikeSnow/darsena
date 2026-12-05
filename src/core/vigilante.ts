// Vigilante de la simulación (hito 17): lo que en Gazebo se ve tarde (un robot que se hunde en el suelo o que
// «explota»), detectado y avisado en cuanto pasa, con el cuerpo y el instante:
//   penetración: un contacto con más de `penetracionMax` [m] (por defecto 5 mm): geometrías que se atraviesan,
//                contactos demasiado blandos o mallas mal escaladas
//   energía:     la energía cinética, ya por encima de 0,01 J, se duplica en cada una de cinco revisiones seguidas
//                (0,5 s) y pasa de 1 J: crecimiento exponencial sostenido, el de una inestabilidad numérica o unas
//                restricciones incompatibles (echar a andar desde parado crece mucho, pero menos tiempo). Un movimiento por orden acelera y frena, y no avisa (un balance con el trabajo de los
//                actuadores no sirve: el amortiguamiento de los servos se integra de forma implícita y su fuerza
//                publicada no es la aplicada)
//   no finito:   posiciones o velocidades NaN o infinitas
// Cada aviso, como mucho una vez por segundo y por tipo; en ROS, /darsena/avisos (std_msgs/String).
import type { Sim } from './sim';

export interface Aviso {
  t: number;
  tipo: 'penetracion' | 'energia' | 'no_finito';
  mensaje: string;
}

export class Vigilante {
  penetracionMax = 0.005;
  private siguiente = 0;
  private energiaAnterior: number | null = null;
  /** Revisiones seguidas en que la energía cinética se ha duplicado. */
  private crecimientos = 0;
  private energiaInicio = 0;
  private readonly ultimo = new Map<string, number>();
  readonly avisos: Aviso[] = [];

  constructor(private readonly sim: Sim) {}

  private nombreCuerpo(geom: number): string {
    const m = this.sim.model as unknown as { geom_bodyid: Int32Array };
    const b = m.geom_bodyid[geom];
    for (const [n, i] of this.sim.bodies) if (i === b) return n;
    return b === 0 ? 'mundo' : `cuerpo ${b}`;
  }

  /** Energía cinética ½·q̇ᵀ·M·q̇ (mj_energyVel). */
  private energia(): number {
    const mj = this.sim.mj as unknown as { mj_energyVel(m: unknown, d: unknown): void };
    mj.mj_energyVel(this.sim.model, this.sim.data);
    return (this.sim.data as unknown as { energy: Float64Array }).energy[1];
  }

  /** Veces que MuJoCo ha visto posiciones, velocidades o aceleraciones no válidas (mjWARN_BADQPOS/QVEL/QACC) y ha reiniciado los datos. */
  private reinicios(): number {
    const ws = (this.sim.data as unknown as { warning: { get(i: number): { number: number; delete?(): void } | undefined } }).warning;
    let n = 0;
    for (const i of [4, 5, 6]) {
      const w = ws.get(i);
      n += w?.number ?? 0;
      w?.delete?.();
    }
    return n;
  }
  private reiniciosVistos = 0;

  /** Llamar tras cada paso: comprueba cada 0,1 s y devuelve los avisos nuevos. */
  revisar(): Aviso[] {
    const s = this.sim;
    if (s.time + 1e-9 < this.siguiente) return [];
    this.siguiente = s.time + 0.1;
    const nuevos: Aviso[] = [];
    const avisar = (tipo: Aviso['tipo'], mensaje: string) => {
      if (s.time - (this.ultimo.get(tipo) ?? -Infinity) < 1) return;
      this.ultimo.set(tipo, s.time);
      const a = { t: s.time, tipo, mensaje };
      nuevos.push(a);
      this.avisos.push(a);
    };
    const reinicios = this.reinicios();
    if (!Array.from(s.qpos).every(Number.isFinite) || !Array.from(s.qvel).every(Number.isFinite) || reinicios > this.reiniciosVistos)
      avisar('no_finito', 'aceleraciones o posiciones no finitas: la simulación ha divergido (MuJoCo la ha reiniciado)');
    this.reiniciosVistos = reinicios;
    let peor: { dist: number; g1: number; g2: number } | null = null;
    for (const c of s.contactos()) if (!peor || c.dist < peor.dist) peor = c;
    if (peor && -peor.dist > this.penetracionMax)
      avisar('penetracion', `${this.nombreCuerpo(peor.g1)} y ${this.nombreCuerpo(peor.g2)} se atraviesan ${(-peor.dist * 1000).toFixed(1)} mm (contacto blando, malla mal escalada o geometría que empieza dentro de otra)`);
    const e = this.energia();
    if (this.energiaAnterior !== null && Number.isFinite(e)) {
      if (e > 2 * this.energiaAnterior && this.energiaAnterior > 0.01) {
        if (this.crecimientos === 0) this.energiaInicio = this.energiaAnterior;
        this.crecimientos++;
      } else this.crecimientos = 0;
      if (this.crecimientos >= 5 && e > 1)
        avisar('energia', `la energía cinética crece sin parar: de ${this.energiaInicio.toExponential(2)} J a ${e.toFixed(2)} J en ${(this.crecimientos / 10).toFixed(1)} s (paso demasiado largo, restricciones incompatibles o un actuador desbocado)`);
    }
    this.energiaAnterior = e;
    return nuevos;
  }
}
