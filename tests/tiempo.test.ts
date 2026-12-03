// Hito 6: bucle de tiempo real paso a paso, lockstep repetible y medidas de jitter y latencia.
// Se prueba con un reloj de pared falso: así los tests no dependen de la carga de la máquina.
import { describe, expect, it } from 'vitest';
import { Histograma } from '../src/tiempo/jitter';
import { Bucle, Plataforma } from '../src/tiempo/bucle';
import { MedidorLazo } from '../src/tiempo/lazo';
import { SimRunner } from '../src/core/runner';
import { Rng } from '../src/core/rng';

/** Reloj falso: `dormir` y `esperar` avanzan el tiempo; `ceder` ejecuta las tareas pendientes y avanza 2 µs. */
class RelojFalso implements Plataforma {
  t = 0;
  tareas: (() => void)[] = [];
  dormidoMs = 0;
  constructor(readonly granularidad = 15.6) {}
  ahora = () => this.t;
  dormir = (ms: number) => {
    // como Windows: no despierta antes de la granularidad
    const d = Math.max(ms, this.granularidad);
    this.t += d;
    this.dormidoMs += d;
  };
  ceder = async () => {
    this.t += 0.002;
    const pendientes = this.tareas;
    this.tareas = [];
    for (const f of pendientes) f();
  };
  esperar = async (ms: number) => {
    this.t += Math.max(ms, 1);
    await this.ceder();
  };
}

describe('histograma', () => {
  it('da los percentiles a la resolución de sus casillas', () => {
    const h = new Histograma(0.01, 100);
    for (let i = 1; i <= 1000; i++) h.añadir(i / 100); // 0,01 … 10 ms
    const r = h.resumen();
    expect(r.n).toBe(1000);
    expect(r.p50).toBeCloseTo(5, 1);
    expect(r.p99).toBeCloseTo(9.9, 1);
    expect(r.max).toBeCloseTo(10, 6);
    expect(r.media).toBeCloseTo(5.005, 3);
  });
  it('lo que pasa del tope cuenta en la última casilla sin perder el máximo', () => {
    const h = new Histograma(1, 10);
    h.añadir(500);
    expect(h.resumen().max).toBe(500);
    expect(h.percentil(1)).toBe(11);
  });
});

describe('bucle en tiempo real', () => {
  const dt = 0.002;
  const simFalsa = () => {
    const s = { dt, pasos: 0, instantes: [] as number[], paso() {}, puedeAvanzar: () => true };
    return s;
  };

  it('da cada paso en su instante (jitter < 0,01 ms con reloj ideal) y sostiene 1,00×', async () => {
    const reloj = new RelojFalso();
    const s = simFalsa();
    s.paso = () => {
      s.pasos++;
      s.instantes.push(reloj.t);
    };
    const b = new Bucle(s, reloj);
    const calibracion = reloj.dormidoMs; // medirGranularidad duerme 5 veces al crear el bucle
    await b.correr(() => s.pasos < 3000); // 6 s simulados
    const e = b.estado();
    // 3000 pasos de 2 ms: el último toca a los 6000 ms del origen
    expect(s.instantes.at(-1)! - s.instantes[0]).toBeCloseTo(5998, 0);
    expect(e.jitterTotal.p99).toBeLessThanOrEqual(0.01);
    expect(e.rtf).toBeCloseTo(1, 2);
    expect(e.resincronizaciones).toBe(0);
    // duerme en grueso cuando le sobra tiempo: casi nada, porque cada periodo (2 ms) es menor que 15,6 ms
    expect(reloj.dormidoMs - calibracion).toBe(0);
  });

  it('con un periodo largo duerme en grueso y aun así llega a tiempo', async () => {
    const reloj = new RelojFalso();
    const s = { ...simFalsa(), dt: 0.05 };
    let pasos = 0;
    s.paso = () => void pasos++;
    const b = new Bucle(s, reloj);
    await b.correr(() => pasos < 100);
    expect(reloj.dormidoMs).toBeGreaterThan(2000); // de los 5 s, la mayor parte durmiendo
    expect(b.estado().jitterTotal.p99).toBeLessThanOrEqual(0.01);
  });

  it('sin aislamiento (web pública): espera con temporizadores de 15,6 ms y aun así sostiene 1,00×', async () => {
    const reloj = new RelojFalso();
    const sinDormir: Plataforma = { ...reloj, ahora: reloj.ahora, ceder: reloj.ceder, dormir: null, esperar: async (ms) => reloj.esperar(Math.max(ms, 15.6)) };
    const s = simFalsa();
    s.paso = () => void s.pasos++;
    const b = new Bucle(s, sinDormir);
    await b.correr(() => s.pasos < 5000); // 10 s
    const e = b.estado();
    expect(e.espera).toBe('temporizador');
    expect(e.rtf).toBeGreaterThan(0.99);
    expect(e.resincronizaciones).toBe(0);
    expect(e.jitterTotal.max).toBeLessThan(17); // a ráfagas, como el bucle antiguo, pero sin perder ritmo
  });

  it('un bloqueo largo no se recupera a ráfagas: resincroniza', async () => {
    const reloj = new RelojFalso();
    const s = simFalsa();
    s.paso = () => {
      s.pasos++;
      if (s.pasos === 100) reloj.t += 1000; // la máquina se queda colgada 1 s
    };
    const b = new Bucle(s, reloj);
    await b.correr(() => s.pasos < 500);
    expect(b.estado().resincronizaciones).toBe(1);
  });

  it('un mando que llega entre dos pasos se aplica en el paso siguiente (no espera a un lote)', async () => {
    const reloj = new RelojFalso();
    const s = simFalsa();
    let mandoEn = -1;
    let aplicadoEn = -1;
    let mando = false;
    s.paso = () => {
      s.pasos++;
      if (mando && aplicadoEn < 0) aplicadoEn = reloj.t;
      if (s.pasos === 50) {
        // el mando llega por el bucle de eventos 0,7 ms después de este paso
        const llega = reloj.t + 0.7;
        const comprobar = () => {
          if (reloj.t >= llega) {
            mando = true;
            mandoEn = reloj.t;
          } else reloj.tareas.push(comprobar);
        };
        reloj.tareas.push(comprobar);
      }
    };
    const b = new Bucle(s, reloj);
    await b.correr(() => s.pasos < 200);
    expect(aplicadoEn - mandoEn).toBeLessThanOrEqual(2.01); // como mucho un paso de física
  });
});

describe('lockstep', () => {
  /**
   * Controlador falso que responde a cada /clock (cada 20 ms simulados) con una máscara de válvulas que depende
   * del estado; su respuesta tarda un número aleatorio de vueltas del bucle de eventos (distinto en cada ejecución).
   */
  async function ejecutar(modo: 'lockstep' | 'rapido', semillaRetardos: number) {
    const reloj = new RelojFalso();
    const runner = await SimRunner.create('mesa_rpo', 1);
    const retardo = new Rng(semillaRetardos);
    runner.ros = {
      async publish(topic) {
        if (topic !== '/clock') return true;
        let vueltas = Math.floor(retardo.next() * 30);
        const responder = () => {
          if (vueltas-- > 0) return void reloj.tareas.push(responder);
          // un controlador todo/nada determinista que lleva el caza a x = 0 (oscila: el momento importa)
          const x = runner.sim.joint('caza_x');
          runner.setRosValves(x.q + 0.5 * x.v > 0 ? 0b0010 : 0b0001);
        };
        reloj.tareas.push(responder);
        return true;
      },
    };
    if (modo === 'lockstep') runner.setLockstep(0.02);
    // cada paso cuesta 20 µs de pared (si no, el modo rápido nunca cedería el turno al controlador)
    const paso = () => {
      runner.step(1);
      reloj.t += 0.02;
    };
    const b = new Bucle({ dt: runner.sim.dt, paso, puedeAvanzar: () => runner.puedeAvanzar() }, reloj);
    b.modo = modo;
    let guarda = 0;
    await b.correr(() => runner.sim.time < 2 && ++guarda < 1e6);
    const huella = runner.sim.hash();
    const espera = b.estado().esperaControl;
    runner.dispose();
    return { huella, espera };
  }

  it('es repetible bit a bit aunque el controlador tarde distinto cada vez', async () => {
    const a = await ejecutar('lockstep', 1);
    const b = await ejecutar('lockstep', 2);
    const c = await ejecutar('lockstep', 3);
    expect(a.huella).toBe(b.huella);
    expect(a.huella).toBe(c.huella);
    expect(a.espera.n).toBeGreaterThan(50); // de verdad esperó al controlador
  });

  it('sin lockstep, el mismo controlador con otros retardos da otra trayectoria', async () => {
    const a = await ejecutar('rapido', 1);
    const b = await ejecutar('rapido', 2);
    expect(a.huella).not.toBe(b.huella);
  });

  it('no espera en el primer periodo ni entre fronteras', async () => {
    const runner = await SimRunner.create('mesa_rpo', 1);
    runner.setLockstep(0.01);
    expect(runner.puedeAvanzar()).toBe(true);
    runner.step(4); // 8 ms
    expect(runner.puedeAvanzar()).toBe(true);
    runner.step(1); // 10 ms: frontera sin mando
    expect(runner.puedeAvanzar()).toBe(false);
    runner.setRosValves(0);
    expect(runner.puedeAvanzar()).toBe(true);
    expect(runner.puedeAvanzar()).toBe(true); // ya consumido: sigue hasta la siguiente frontera
    runner.dispose();
  });
});

describe('lockstep con mandos articulares', () => {
  it('reenvía la frontera con el mismo sello, ignora mandos atrasados y no deja que un duplicado salte una frontera', async () => {
    const runner = await SimRunner.create('brazo', 1);
    const enviados: { topic: string; stamp: bigint }[] = [];
    runner.ros = {
      async publish(topic, _type, _payload, stamp) {
        if (topic === '/joint_states') enviados.push({ topic, stamp });
        return true;
      },
    };
    runner.jointStatePeriod = 0.002;
    runner.setLockstep(0.002);
    runner.step(1); // t = 2 ms: frontera; se publica /joint_states de t = 2 ms
    expect(runner.puedeAvanzar()).toBe(false);
    expect(runner.reenviarFrontera()).toBeGreaterThan(0);
    const js = enviados.filter((e) => e.topic === '/joint_states');
    expect(js.at(-1)!.stamp).toBe(js.at(-2)!.stamp); // el reenvío lleva el mismo sello
    // un mando atrasado (respuesta a una frontera anterior) no cuenta ni se aplica
    const antes = Float64Array.from(runner.sim.ctrl);
    runner.setJointCommands(['art_1'], [0.7], [], -0.002);
    expect(runner.puedeAvanzar()).toBe(false);
    expect(Array.from(runner.sim.ctrl)).toEqual(Array.from(antes));
    // la respuesta buena, dos veces (al original y al reenvío): pasa esta frontera, pero no la siguiente
    runner.setJointCommands(['art_1'], [0.7], [], 0.002);
    runner.setJointCommands(['art_1'], [0.7], [], 0.002);
    expect(runner.puedeAvanzar()).toBe(true);
    runner.step(1); // t = 4 ms: frontera nueva
    expect(runner.puedeAvanzar()).toBe(false);
    runner.dispose();
  });
});

describe('latencia del lazo', () => {
  it('empareja cada medida con su mando y cuenta las que no vuelven mientras el controlador está activo', () => {
    const m = new MedidorLazo();
    for (let k = 0; k < 1200; k++) {
      m.publicado(k * 0.001, k);
      // el controlador arranca en la 100 y se para en la 1100; entre medias pierde 10
      if (k >= 100 && k < 1100 && k % 100 !== 7) m.respuesta(k * 0.001, k + 1.5);
    }
    const r = m.resumen();
    expect(r.enviados).toBe(1200);
    expect(r.respondidos).toBe(990);
    expect(r.perdidos).toBe(10); // 107, 207 … 1007; las de antes de la 100 y después de la 1099 no cuentan
    expect(r.latencia.p99).toBeCloseTo(1.5, 1);
  });
});
