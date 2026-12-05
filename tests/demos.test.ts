// Demos (tareas de escenario, src/core/tareas.ts): el UR5e mueve piezas de ajedrez y dos Crazyflie vuelan en cola.
import { describe, expect, it, beforeAll } from 'vitest';
import { readFileSync } from 'node:fs';
import { SimRunner } from '../src/core/runner';
import { asegurarModelo } from '../src/modelos/descarga';
import { aV2, validarEscenario, type EscenarioV2 } from '../src/escenarios/escenario';

const leer = (f: string) => aV2(JSON.parse(readFileSync(`escenarios/${f}.json`, 'utf8'))) as EscenarioV2;

describe('demos', () => {
  beforeAll(async () => {
    for (const m of ['ur5e', 'robotiq_2f85', 'crazyflie']) await asegurarModelo(m);
  }, 300000);

  it('ajedrez: cada pieza a su casilla, de pie, sin mover las demás', async () => {
    const e = leer('ur5e-ajedrez');
    expect(validarEscenario(e)).toEqual([]);
    const r = await SimRunner.create(e, 1);
    const s = r.sim;
    const t = e.tarea as Extract<NonNullable<EscenarioV2['tarea']>, { tipo: 'recoger' }>;
    const errores = (r.tarea as unknown as { erroresIk: number[] }).erroresIk;
    expect(Math.max(...errores)).toBeLessThan(1e-3);
    const piezas = [...s.bodies.keys()].filter((b) => b.startsWith('pieza_'));
    const antes = new Map(piezas.map((b) => [b, s.bodyPose(b).p]));
    while (r.tarea!.estado !== 'hecho' && s.time < 120) r.step(250);
    r.step(500);
    const movidas = new Set<string>();
    for (const m of t.movimientos) {
      // la pieza que estaba en «de»
      const b = piezas.find((x) => Math.hypot(antes.get(x)![0] - m.de[0], antes.get(x)![1] - m.de[1]) < 0.01)!;
      movidas.add(b);
      const p = s.bodyPose(b);
      const d = Math.hypot(p.p[0] - m.a[0], p.p[1] - m.a[1]);
      // de pie: el eje z de la pieza casi vertical
      const [w, x, y] = p.q;
      const inclinacion = Math.acos(Math.min(1, 1 - 2 * (x * x + y * y))) * (180 / Math.PI);
      console.log(`${b}: a ${(d * 1000).toFixed(1)} mm de su casilla, inclinada ${inclinacion.toFixed(1)}° (w ${w.toFixed(3)})`);
      expect(d, b).toBeLessThan(0.012);
      expect(inclinacion, b).toBeLessThan(10);
    }
    for (const b of piezas)
      if (!movidas.has(b)) {
        const p0 = antes.get(b)!;
        const p = s.bodyPose(b).p;
        expect(Math.hypot(p[0] - p0[0], p[1] - p0[1]), b).toBeLessThan(0.006);
      }
    console.log(`ajedrez hecho en ${s.time.toFixed(1)} s`);
    r.dispose();
  }, 600000);

  it('cola: dos Crazyflie siguen la ruta, uno detrás de otro, y aterrizan', async () => {
    const e = leer('crazyflie-cola');
    expect(validarEscenario(e)).toEqual([]);
    const r = await SimRunner.create(e, 1);
    const s = r.sim;
    expect(r.drones.length).toBe(2);
    let errMax = 0;
    let errSum = 0;
    let n = 0;
    let sepMin = Infinity;
    while (s.time < 50) {
      r.step(50);
      if (s.time > 7 && s.time < 42) {
        for (const d of r.drones) {
          const err = Math.hypot(...d.verdad.p.map((x, i) => x - d.objetivo.p[i]));
          errMax = Math.max(errMax, err);
          errSum += err;
          n++;
        }
        const [a, b] = r.drones.map((d) => d.verdad.p);
        sepMin = Math.min(sepMin, Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]));
      }
    }
    console.log(`cola: error de seguimiento medio ${((errSum / n) * 100).toFixed(1)} cm, máximo ${(errMax * 100).toFixed(1)} cm; separación mínima ${sepMin.toFixed(2)} m`);
    expect(errSum / n).toBeLessThan(0.1);
    expect(errMax).toBeLessThan(0.3);
    // 2 s a 0,6 m/s: unos 1,2 m de ruta entre los dos
    expect(sepMin).toBeGreaterThan(0.8);
    while (s.time < 60) r.step(250);
    for (const d of r.drones) expect(d.verdad.p[2]).toBeLessThan(0.1);
    r.dispose();
  }, 600000);
});
