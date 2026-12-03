// Hito 16: imperfecciones del hardware real en los mandos de ROS (latencia, jitter, pérdidas, saturación de
// velocidad, zona muerta y holgura).
import { describe, expect, it } from 'vitest';
import { HardwareImperfecto } from '../src/core/imperfecciones';
import { Rng } from '../src/core/rng';
import { SimRunner } from '../src/core/runner';
import type { EscenarioV2 } from '../src/escenarios/escenario';

const brazo = (imperfecciones: EscenarioV2['imperfecciones']): EscenarioV2 => ({ version: 2, nombre: 'brazo', categoria: 'terrestre', mundo: { tipo: 'predefinido', escena: 'brazo' }, imperfecciones });

describe('imperfecciones del hardware', () => {
  it('latencia: la consigna llega 50 ms después (en el paso que toca)', async () => {
    const r = await SimRunner.create(brazo({ latencia: 0.05 }), 1);
    const s = r.sim;
    r.setJointCommands(['art_1'], [0.5], [], s.time);
    const t0 = s.time;
    let tCambio = -1;
    for (let k = 0; k < 100 && tCambio < 0; k++) {
      r.step(1);
      if (Math.abs(s.ctrl[s.actuators.get('art_1')!] - 0.5) < 1e-12) tCambio = s.time - t0;
    }
    // se aplica en el paso que empieza en t0 + 0,05 (el ctrl se ve al acabar ese paso)
    expect(tCambio).toBeGreaterThanOrEqual(0.05);
    expect(tCambio).toBeLessThan(0.05 + 2 * s.dt + 1e-9);
    expect(s.ctrl[s.actuators.get('art_1')!]).toBeCloseTo(0.5, 12);
    r.dispose();
  });

  it('pérdidas: con un 30 %, se pierden 30 ± 3 de cada 100 en 2000 mandos', () => {
    const h = new HardwareImperfecto({ perdida: 0.3 }, new Rng(5));
    for (let k = 0; k < 2000; k++) h.enviar(k * 0.002, ['a'], [k]);
    expect(Math.abs(h.perdidos / h.enviados - 0.3)).toBeLessThan(0.03);
  });

  it('holgura, zona muerta y saturación de velocidad', () => {
    const h = new HardwareImperfecto({ holgura: 0.1, zonaMuerta: 0.01, velocidadMax: 1 }, new Rng(1));
    const dt = 0.002;
    let t = 0;
    const correr = (s: number) => {
      let out = 0;
      for (let k = 0; k < s / dt; k++, t += dt) out = h.paso(t, dt, () => 0).get('a') ?? 0;
      return out;
    };
    h.enviar(t, ['a'], [0.5]);
    // saturación: a 1 rad/s, en 0,2 s el motor ha subido 0,2 rad y la salida va 0,05 por detrás (medio juego)
    expect(correr(0.2)).toBeCloseTo(0.2 - 0.05, 6);
    // el motor se para a la zona muerta de la consigna (0,49) y la salida, medio juego por detrás
    expect(correr(1)).toBeCloseTo(0.5 - 0.01 - 0.05, 6);
    // vuelta atrás: el motor baja hasta la zona muerta de 0,45 (0,458), dentro del juego: la salida no se mueve
    h.enviar(t, ['a'], [0.45]);
    expect(correr(0.5)).toBeCloseTo(0.44, 6);
    // un cambio de 3 mrad (dentro de la zona muerta) tampoco mueve el motor
    h.enviar(t, ['a'], [0.455]);
    expect(correr(0.2)).toBeCloseTo(0.44, 6);
  });

  it('sin imperfecciones, el runner aplica los mandos como siempre (misma huella)', async () => {
    const a = await SimRunner.create('brazo', 2);
    const b = await SimRunner.create(brazo(undefined), 2);
    for (const r of [a, b]) {
      r.setJointCommands(['art_1', 'art_2'], [0.3, -0.2], [], 0);
      r.step(400);
    }
    expect(b.sim.hash()).toBe(a.sim.hash());
    a.dispose();
    b.dispose();
  });
});
