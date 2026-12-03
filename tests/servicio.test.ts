// Hito 13: brazo en órbita. Sin anclaje, al mover el brazo la base se mueve y el centro de masas del conjunto no;
// el momento se conserva. La captura completa (escenarios/servicio-captura.json) la comprueba escenarios.test.ts.
import { describe, expect, it } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { dls } from '../src/core/espacio/servicio';
import { norma, res } from '../src/core/espacio/vec';
import type { EscenarioV2 } from '../src/escenarios/escenario';

describe('servicio en órbita', () => {
  it('mínimos cuadrados amortiguados: con λ → 0 resuelve J·q̇ = ẋ', () => {
    const J = [0, 1, 2, 3, 4, 5].map((r) => [0, 1, 2, 3, 4, 5].map((c) => (r === c ? 2 : 0.3 * Math.sin(r + 2 * c))));
    const x = [0.1, -0.2, 0.05, 0.3, 0, -0.1];
    const q = dls(J, x, 1e-6);
    J.forEach((r, i) => expect(r.reduce((s, v, k) => s + v * q[k], 0)).toBeCloseTo(x[i], 8));
  });

  it('al mover el brazo la base reacciona; el centro de masas y los momentos del conjunto no cambian', async () => {
    const e: EscenarioV2 = { version: 2, nombre: 's', categoria: 'espacio', mundo: { tipo: 'espacio', paso: 0.005, integrador: 'RK4' }, modelos: [{ id: 'servicio_orbital' }] };
    const r = await SimRunner.create(e, 1);
    const l = r.servicio!;
    const s = r.sim;
    const com = () => {
      const m = s.model as unknown as { body_subtreemass: Float64Array };
      const [ms, mc] = [m.body_subtreemass[s.bodies.get('servicio')!], m.body_subtreemass[s.bodies.get('cliente')!]];
      return [0, 1, 2].map((i) => (s.sensor('com_servicio')[i] * ms + s.sensor('com_cliente')[i] * mc) / (ms + mc));
    };
    s.forward();
    const c0 = com();
    const base0 = s.bodyPose('servicio');
    l.velocidad = { v: [0, 0.15, 0.1], w: [0, 0, 0] }; // el efector hacia un lado y arriba durante 4 s
    r.step(800);
    l.velocidad = { v: [0, 0, 0], w: [0, 0, 0] };
    r.step(400);
    const base1 = s.bodyPose('servicio');
    const desplazamiento = norma(res(base1.p, base0.p));
    const giro = 2 * Math.acos(Math.min(1, Math.abs(base0.q[0] * base1.q[0] + base0.q[1] * base1.q[1] + base0.q[2] * base1.q[2] + base0.q[3] * base1.q[3])));
    expect(desplazamiento).toBeGreaterThan(0.005); // la base se ha movido (cm)
    expect(giro).toBeGreaterThan(0.002); // y girado
    expect(norma(res(com(), c0))).toBeLessThan(1e-4); // el centro de masas del conjunto, quieto (< 0,1 mm: error de integración)
    const { L, P } = l.momento();
    expect(norma(L)).toBeLessThan(1e-4); // partiendo de reposo: cero (frente a m·v del orden de 4 N·s al mover el brazo)
    expect(norma(P)).toBeLessThan(1e-4);
    r.dispose();
  });
});
