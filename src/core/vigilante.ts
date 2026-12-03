// Vigilante de la simulación (hito 17): lo que en Gazebo se ve tarde (un robot que se hunde en el suelo o que
// «explota»), detectado y avisado en cuanto pasa, con el cuerpo y el instante:
//   penetración: un contacto con más de `penetracionMax` [m] (por defecto 5 mm): geometrías que se atraviesan,
//                contactos demasiado blandos o mallas mal escaladas
//   energía:     la energía cinética se multiplica por más de 10 en 0,1 s y supera 1 J (inestabilidad numérica,
//                restricciones incompatibles)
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
  private energiaAnterior = 0;
  private readonly ultimo = new Map<string, number>();
  readonly avisos: Aviso[] = [];

  constructor(private readonly sim: Sim) {}

  private nombreCuerpo(geom: number): string {
    const m = this.sim.model as unknown as { geom_bodyid: Int32Array };
    const b = m.geom_bodyid[geom];
    for (const [n, i] of this.sim.bodies) if (i === b) return n;
    return b === 0 ? 'mundo' : `cuerpo ${b}`;
  }

  /** Energía cinética ½·q̇ᵀ·M·q̇ (aproximada con la diagonal de la matriz de masas: basta para ver saltos). */
  private energiaCinetica(): number {
    const m = this.sim.model as unknown as { nv: number; dof_M0?: Float64Array };
    const v = this.sim.qvel;
    const M0 = m.dof_M0;
    let e = 0;
    for (let i = 0; i < m.nv; i++) e += 0.5 * (M0 ? M0[i] : 1) * v[i] * v[i];
    return e;
  }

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
    if (!Array.from(s.qpos).every(Number.isFinite) || !Array.from(s.qvel).every(Number.isFinite)) avisar('no_finito', 'posiciones o velocidades no finitas: la simulación ha divergido');
    let peor: { dist: number; g1: number; g2: number } | null = null;
    for (const c of s.contactos()) if (!peor || c.dist < peor.dist) peor = c;
    if (peor && -peor.dist > this.penetracionMax)
      avisar('penetracion', `${this.nombreCuerpo(peor.g1)} y ${this.nombreCuerpo(peor.g2)} se atraviesan ${(-peor.dist * 1000).toFixed(1)} mm (contacto blando, malla mal escalada o geometría que empieza dentro de otra)`);
    const e = this.energiaCinetica();
    if (e > 1 && e > 10 * this.energiaAnterior) avisar('energia', `la energía cinética pasa de ${this.energiaAnterior.toFixed(2)} J a ${e.toFixed(2)} J en 0,1 s: inestabilidad (paso demasiado largo, restricciones incompatibles o un actuador desbocado)`);
    this.energiaAnterior = e;
    return nuevos;
  }
}
