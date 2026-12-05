// Hito 17 (pendiente del 13): la marcha del Go2 con la política entrenada (PPO, residual sobre el lazo cerrado)
// frente a la marcha sola: seguimiento de la velocidad pedida y empujones laterales mientras anda.
import { describe, expect, it, beforeAll } from 'vitest';
import { existsSync, readFileSync } from 'node:fs';
import { SimRunner } from '../src/core/runner';
import { asegurarModelo } from '../src/modelos/descarga';
import { MarchaGo2 } from '../src/core/cuadrupedo';
import { Politica } from '../src/core/politica';
import type { Command } from '../src/core/vehicles';
import type { EscenarioV2 } from '../src/escenarios/escenario';

const E: EscenarioV2 = { version: 2, nombre: 'go2', categoria: 'terrestre', mundo: { tipo: 'terrestre' }, modelos: [{ id: 'go2', pos: [0, 0, 0.35] }] };
const MANDOS: Command[] = [
  { v: [0.4, 0, 0], w: 0 },
  { v: [0.6, 0, 0], w: 0 },
  { v: [0, 0.25, 0], w: 0 },
  { v: [0.3, 0, 0], w: 0.5 },
  { v: [-0.2, 0, 0], w: 0 },
];

/** Error RMS de seguimiento (vx, vy, ωz) entre 2 y 6 s de un mando; con `empuje`, 60 N de lado durante 0,15 s a los 3 s. */
async function probar(conPolitica: boolean, cmd: Command, empuje = 0) {
  const r = await SimRunner.create(E, 1);
  const g = r.vehicle as MarchaGo2;
  if (!conPolitica) g.politica = null;
  const s = r.sim;
  r.step(Math.round(0.5 / s.dt));
  const t0 = s.time;
  const base = s.bodies.get('base')!;
  const xf = (s.data as unknown as { xfrc_applied: Float64Array }).xfrc_applied;
  let e2 = 0;
  let n = 0;
  let caido = false;
  while (s.time - t0 < 6) {
    const t = s.time - t0;
    xf[6 * base + 1] = empuje && t >= 3 && t < 3.15 ? empuje : 0;
    r.setCommand(cmd);
    r.step(1);
    const b = s.bodyPose('base');
    const [w, x, y, z] = b.q;
    if (b.p[2] < 0.15 || 1 - 2 * (x * x + y * y) < 0.5) caido = true;
    if (t > 2 && Math.round(t / s.dt) % 10 === 0) {
      const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
      const v = s.qvel;
      const vx = Math.cos(yaw) * v[0] + Math.sin(yaw) * v[1];
      const vy = -Math.sin(yaw) * v[0] + Math.cos(yaw) * v[1];
      e2 += (vx - cmd.v[0]) ** 2 + (vy - cmd.v[1]) ** 2 + 0.25 * (v[5] - cmd.w) ** 2;
      n++;
    }
  }
  r.dispose();
  return { rms: Math.sqrt(e2 / n), caido };
}

describe('Go2: política entrenada', () => {
  beforeAll(async () => {
    await asegurarModelo('go2');
  }, 300000);

  it('se carga de la ficha (modelos/go2/politica.json) y da 12 acciones', async () => {
    expect(existsSync('modelos/go2/politica.json')).toBe(true);
    const r = await SimRunner.create(E, 1);
    const g = r.vehicle as MarchaGo2;
    expect(g.politica).not.toBeNull();
    const p = new Politica(JSON.parse(readFileSync('modelos/go2/politica.json', 'utf8')));
    expect(p.accion(g.observacion(r.sim, { v: [0.4, 0, 0], w: 0 })).length).toBe(12);
    r.dispose();
  });

  it('sigue la velocidad pedida mejor que la marcha sola, y aguanta los empujones', async () => {
    const filas: string[] = [];
    let sola = 0;
    let con = 0;
    for (const c of MANDOS) {
      const a = await probar(false, c);
      const b = await probar(true, c);
      sola += a.rms;
      con += b.rms;
      filas.push(`(${c.v[0]}, ${c.v[1]}, ${c.w}): sola ${a.rms.toFixed(3)}, con política ${b.rms.toFixed(3)}`);
      expect(b.caido, `cae con la política en ${JSON.stringify(c)}`).toBe(false);
    }
    const empujes = [];
    for (const f of [40, 80, 120, 160]) {
      const a = await probar(false, MANDOS[0], f);
      const b = await probar(true, MANDOS[0], f);
      empujes.push(`${f} N: sola ${a.caido ? 'cae' : `aguanta (${a.rms.toFixed(3)})`}, con política ${b.caido ? 'cae' : `aguanta (${b.rms.toFixed(3)})`}`);
      if (!a.caido) expect(b.caido).toBe(false);
    }
    console.log(`error RMS de seguimiento [m/s]:\n  ${filas.join('\n  ')}\n  media: sola ${(sola / MANDOS.length).toFixed(3)}, con política ${(con / MANDOS.length).toFixed(3)}\nempujones laterales a 0,4 m/s:\n  ${empujes.join('\n  ')}`);
    expect(con).toBeLessThan(sola);
  }, 600000);
});
