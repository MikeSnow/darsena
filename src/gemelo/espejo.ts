// Modo espejo en vivo (deuda del hito 11, hito 17): el gemelo recibe las mismas órdenes que el robot (válvulas y
// rueda) y avanza al ritmo de las poses del robot (sus sellos: sin /clock propio), y en cada pose medida da el error
// entre los dos. Cada `ventana` segundos se vuelve a anclar a lo medido (posición, rumbo y la velocidad estimada con
// las últimas poses): así el error dice cuánto se aparta el gemelo en una ventana, no la deriva acumulada desde el
// arranque. En ROS lo conecta espejoRos.ts (/gemelo/…); aquí no hay ROS, para poder probarlo.
import { SimRunner } from '../core/runner';
import { aplicar, type Parametros } from './ajuste';

export interface PoseMedida {
  t: number;
  x: number;
  y: number;
  th: number;
}
export interface ErrorEspejo {
  t: number;
  /** Error de posición [m] y de rumbo [rad] del gemelo frente a lo medido. */
  error: number;
  errorRumbo: number;
  /** Segundos desde el último anclaje. */
  enVentana: number;
  gemelo: PoseMedida;
}

const envolver = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

export class Espejo {
  ventana = 10;
  private ordenes: { t: number; mascara?: number; rueda?: number }[] = [];
  private historia: PoseMedida[] = [];
  private historiaObjetivo: PoseMedida[] = [];
  private forzar = false;
  /** Giro del marcador del objetivo respecto a su cuerpo (el puerto de este caza). */
  giroPuerto = 0;
  /** Tiempo del robot al que corresponde el t = 0 del gemelo (se fija con la primera pose). */
  private t0: number | null = null;
  private anclado = -Infinity;
  /** Última orden con válvulas abiertas (desde entonces, deriva libre: la velocidad se estima con todas las poses). */
  private ultimoEmpuje = -Infinity;
  readonly errores: ErrorEspejo[] = [];
  get pendientes() {
    return this.ordenes.length;
  }

  private constructor(readonly runner: SimRunner) {}

  static async crear(p: Parametros | null, semilla = 1): Promise<Espejo> {
    const r = await SimRunner.create('mesa_rpo', semilla);
    if (p) aplicar(r, p);
    return new Espejo(r);
  }

  /** Hay telemetría de actuadores: las órdenes se ignoran. */
  private conTelemetria = false;

  private encolar(o: { t: number; mascara?: number; rueda?: number }) {
    // en orden de tiempo (las de un mismo instante, en el orden en que llegan)
    let i = this.ordenes.length;
    while (i > 0 && this.ordenes[i - 1].t > o.t) i--;
    this.ordenes.splice(i, 0, o);
    if (o.mascara) this.ultimoEmpuje = Math.max(this.ultimoEmpuje, o.t);
  }

  /** Orden recibida (la misma que va al robot), con el tiempo del robot en que llega (aproximado). */
  orden(t: number, o: { mascara?: number; rueda?: number }) {
    if (!this.conTelemetria) this.encolar({ t, ...o });
  }

  /**
   * Telemetría del robot: lo que aplicó (máscara efectiva y par de la rueda) y en qué instante, exacto. Si llega,
   * sustituye a las órdenes: la rueda da unos 5 rad/s² al caza y 20 ms de error en el instante de una orden son
   * grados de rumbo en pocos segundos.
   */
  actuadores(t: number, mascara: number, par: number) {
    if (!this.conTelemetria) {
      this.conTelemetria = true;
      this.ordenes = this.ordenes.filter((o) => o.t < t);
    }
    this.encolar({ t, mascara, rueda: par });
  }

  private poseGemelo(): PoseMedida {
    const s = this.runner.sim;
    const p = s.bodyPose('caza').p;
    return { t: s.time + (this.t0 ?? 0), x: p[0], y: p[1], th: this.yaw('caza') };
  }

  private yaw(cuerpo: string) {
    const q = this.runner.sim.bodyPose(cuerpo).q;
    return Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
  }

  /** Lleva un cuerpo de la mesa (sus articulaciones x, y, rumbo) a la pose medida, con la velocidad de la deriva. */
  private anclarCuerpo(cuerpo: string, art: [string, string, string], m: PoseMedida, historia: PoseMedida[], giro = 0) {
    const s = this.runner.sim;
    const q = s.qpos;
    const v = s.qvel;
    const [jx, jy, jt] = art.map((a) => s.joints.get(a)!);
    const base = s.bodyPose(cuerpo).p;
    const e = [m.x - base[0], m.y - base[1], envolver(m.th - giro - this.yaw(cuerpo))];
    q[jx.qpos] += e[0];
    q[jy.qpos] += e[1];
    q[jt.qpos] += e[2];
    // reanclaje normal: la velocidad del gemelo, corregida con lo que se ha apartado en la ventana (filtro
    // complementario). Con los mismos actuadores, ese error es la deriva del modelo, y repartido en toda la ventana
    // apenas lleva ruido de la cámara; en maniobra no hay deriva libre larga para ajustar una recta
    const T = m.t - this.anclado;
    if (!this.forzar && Number.isFinite(T) && T >= 0.5) {
      v[jx.dof] += e[0] / T;
      v[jy.dof] += e[1] / T;
      v[jt.dof] += e[2] / T;
      return;
    }
    // velocidad: recta por las poses de la deriva libre desde la última orden de válvulas (hasta 2 s; con ruido de
    // 2 mm en la cámara, 0,3 s de poses darían unos mm/s de error, y eso son centímetros en una ventana de 10 s)
    const desde = Math.max(m.t - 2, this.ultimoEmpuje + 0.2);
    const h = historia.filter((x) => x.t >= (m.t - desde >= 0.3 ? desde : m.t - 0.3));
    if (h.length >= 3) {
      const tm = h.reduce((a, x) => a + x.t, 0) / h.length;
      const den = h.reduce((a, x) => a + (x.t - tm) ** 2, 0);
      const pend = (f: (x: PoseMedida) => number) => {
        const fm = h.reduce((a, x) => a + f(x), 0) / h.length;
        return h.reduce((a, x) => a + (x.t - tm) * (f(x) - fm), 0) / den;
      };
      v[jx.dof] = pend((x) => x.x);
      v[jy.dof] = pend((x) => x.y);
      const th0 = h[0].th;
      v[jt.dof] = pend((x) => th0 + envolver(x.th - th0));
    } else v[jx.dof] = v[jy.dof] = v[jt.dof] = 0;
  }

  private anclar(m: PoseMedida) {
    this.anclarCuerpo('caza', ['caza_x', 'caza_y', 'caza_th'], m, this.historia);
    const o = this.historiaObjetivo[this.historiaObjetivo.length - 1];
    if (o && this.runner.sim.joints.has('obj_x')) this.anclarCuerpo('objetivo', ['obj_x', 'obj_y', 'obj_th'], o, this.historiaObjetivo, this.giroPuerto);
    this.runner.sim.forward();
    this.anclado = m.t;
    this.forzar = false;
  }

  /** Pose medida del objetivo (la cámara ve los dos marcadores): se usa al anclar. */
  objetivo(m: PoseMedida) {
    this.historiaObjetivo.push(m);
    if (this.historiaObjetivo.length > 200) this.historiaObjetivo.shift();
  }

  /** Algo que el gemelo no puede reproducir (un contacto, el acople): se vuelve a anclar con la próxima pose. */
  evento() {
    this.forzar = true;
  }

  /** Pose medida del robot: avanza el gemelo hasta su instante (aplicando las órdenes) y devuelve el error. */
  pose(m: PoseMedida): ErrorEspejo | null {
    this.historia.push(m);
    if (this.historia.length > 200) this.historia.shift();
    const s = this.runner.sim;
    if (this.t0 === null) {
      this.t0 = m.t - s.time;
      this.anclar(m);
      return null;
    }
    while (s.time + this.t0 < m.t - 1e-9) {
      const t = s.time + this.t0;
      while (this.ordenes.length && this.ordenes[0].t <= t + 1e-9) {
        const o = this.ordenes.shift()!;
        if (o.mascara !== undefined) this.runner.lab!.ordenar(o.mascara, false);
        if (o.rueda !== undefined) this.runner.lab!.rueda = o.rueda;
      }
      this.runner.step(1);
    }
    const g = this.poseGemelo();
    const e: ErrorEspejo = { t: m.t, error: Math.hypot(g.x - m.x, g.y - m.y), errorRumbo: Math.abs(envolver(g.th - m.th)), enVentana: m.t - this.anclado, gemelo: g };
    this.errores.push(e);
    if (this.forzar || m.t - this.anclado >= this.ventana - 1e-6) this.anclar(m);
    return e;
  }

  /** Error al final de cada ventana (justo antes de volver a anclar): lo que se aparta el gemelo en `ventana` s. */
  finalesDeVentana(): ErrorEspejo[] {
    return this.errores.filter((e) => e.enVentana >= this.ventana - 1e-6);
  }

  dispose() {
    this.runner.dispose();
  }
}
