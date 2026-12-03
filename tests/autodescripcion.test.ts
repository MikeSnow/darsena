// Hito 17: la autodescripción ROS que se genera de las fichas coincide con lo que la escena publica de verdad
// (topics, tipos, frame_id y frecuencia), sin topics de sensores sin describir.
import { describe, expect, it } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { compararContrato, leerCabecera, type Publicado } from '../src/sensores/contrato';
import { asegurarModelo } from '../src/modelos/descarga';

const rosDeDds = (t: string) => t.replace('::msg::dds_::', '/msg/').replace(/_$/, '');
const SIN_CABECERA = new Set(['rosgraph_msgs/msg/Clock', 'tf2_msgs/msg/TFMessage', 'std_msgs/msg/UInt16', 'std_msgs/msg/String', 'std_msgs/msg/Bool', 'std_msgs/msg/Float32']);

describe('autodescripción', () => {
  for (const [escenario, modelos] of [
    ['escenario:turtlebot3-almacen', ['turtlebot3_burger']],
    ['escenario:go2-marcha', ['go2']],
    ['escenario:ur5e-pick-place', ['ur5e', 'robotiq_2f85']],
    ['diferencial', []],
    ['mesa_rpo', []],
    ['orbita_real', []],
    ['orbita_dos', []],
  ] as [string, string[]][])
    it(`${escenario}: lo descrito es lo publicado`, async () => {
      for (const m of modelos) await asegurarModelo(m);
      const r = await SimRunner.create(escenario, 1);
      const c = r.autodescripcion();
      const vistos = new Map<string, Publicado & { n: number }>();
      r.escucha = (topic, type, payload) => {
        const tipo = rosDeDds(type);
        const v = vistos.get(topic);
        if (v) v.n++;
        else vistos.set(topic, { nombre: topic, tipo, frame_id: SIN_CABECERA.has(tipo) ? undefined : leerCabecera(payload).frame_id, n: 1 });
      };
      r.step(Math.round(4 / r.sim.dt));
      const cmp = compararContrato(c, [...vistos.values()]);
      expect(cmp.diferencias, JSON.stringify(cmp.diferencias)).toEqual([]);
      // frecuencias: ±10 % de la nominal en los 4 s
      for (const t of c.topics.filter((x) => x.hz)) {
        const hz = vistos.get(t.nombre)!.n / 4;
        expect(Math.abs(hz - t.hz!) / t.hz!, `${t.nombre}: ${hz} Hz (descrito ${t.hz})`).toBeLessThan(0.1);
      }
      // los topics de sensores (con cabecera) que se publican están todos descritos
      const sinDescribir = cmp.extra.filter((n) => vistos.get(n)!.frame_id !== undefined);
      console.log(`${escenario}: ${c.topics.length} topics descritos; sin describir: ${cmp.extra.join(', ') || 'ninguno'}`);
      expect(sinDescribir.filter((n) => !n.startsWith('/darsena/')), 'publicados con cabecera y sin describir').toEqual([]);
      r.dispose();
    }, 300000);
});
