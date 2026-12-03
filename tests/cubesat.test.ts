// Hito 13: CubeSat 3U. Piezas del software de vuelo (TRIAD, velocidad desde la actitud) y del laboratorio
// (despliegue de los paneles, par de los magnetopares). Los escenarios cubesat-detumbling y cubesat-sol (en
// escenarios/, que corre tests/escenarios.test.ts) comprueban el criterio: < 0,1°/s en 2 órbitas solo con
// magnetopares y +z al Sol.
import { describe, expect, it } from 'vitest';
import { triad, velocidadEntre } from '../src/control/cubesat';
import { SimRunner } from '../src/core/runner';
import type { EscenarioV2 } from '../src/escenarios/escenario';
import { cross } from '../src/core/espacio/vec';

const rot = (eje: number[], a: number) => {
  const [x, y, z] = eje.map((v) => v / Math.hypot(...eje));
  const [c, s, C] = [Math.cos(a), Math.sin(a), 1 - Math.cos(a)];
  return [c + x * x * C, x * y * C - z * s, x * z * C + y * s, y * x * C + z * s, c + y * y * C, y * z * C - x * s, z * x * C - y * s, z * y * C + x * s, c + z * z * C];
};
const mtv = (R: number[], v: number[]) => [0, 1, 2].map((c) => R[c] * v[0] + R[3 + c] * v[1] + R[6 + c] * v[2]);

describe('CubeSat', () => {
  it('TRIAD recupera la actitud y la velocidad angular sale de dos actitudes', () => {
    const R = rot([0.3, -1, 0.5], 2.1);
    const si = [0.6, 0.64, 0.48];
    const bi = [0.2, -0.9, 0.38];
    const Re = triad(mtv(R, si), mtv(R, bi), si, bi);
    Re.forEach((x, i) => expect(x).toBeCloseTo(R[i], 10));
    // giro de 0,3 rad/s alrededor de un eje del cuerpo durante 5 s
    const R1 = R.map((_, i) => [0, 1, 2].reduce((s, k) => s + R[3 * Math.floor(i / 3) + k] * rot([1, 2, -1], 1.5)[3 * k + (i % 3)], 0));
    const w = velocidadEntre(R, R1, 5);
    const e = [1, 2, -1].map((x) => x / Math.sqrt(6));
    w.forEach((x, i) => expect(x).toBeCloseTo(0.3 * e[i], 9));
  });

  it('los paneles se despliegan con su muelle y se quedan en el tope de 90°; el magnetopar da m × B', async () => {
    const e: EscenarioV2 = { version: 2, nombre: 'cubesat', categoria: 'espacio', mundo: { tipo: 'espacio', paso: 0.02 }, modelos: [{ id: 'cubesat_3u' }] };
    const r = await SimRunner.create(e, 1);
    r.step(1500); // 30 s
    for (const j of ['bisagra_px', 'bisagra_mx', 'bisagra_py', 'bisagra_my']) expect(r.sim.joint(j).q).toBeCloseTo(Math.PI / 2, 2);
    const lab = r.cubesat!;
    lab.magnetopar = [0.2, 0, 0];
    lab.aplicar();
    const x = r.sim.data.xfrc_applied as Float64Array;
    const id = r.sim.bodies.get('cubesat')!;
    const tauCuerpo = mtv(lab.R, [x[6 * id + 3], x[6 * id + 4], x[6 * id + 5]]);
    const esperado = cross([0.2, 0, 0], lab.campoCuerpo);
    tauCuerpo.forEach((t, i) => expect(t).toBeCloseTo(esperado[i], 12));
    expect(Math.hypot(...esperado)).toBeGreaterThan(1e-6); // ~0,2 A·m² × 30 µT
    r.dispose();
  });
});
