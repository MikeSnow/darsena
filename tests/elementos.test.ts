// Hito 17 (editor): cada geom del escenario sabe de qué modelo, sensor u objeto es (para seleccionar pinchando).
import { describe, expect, it, beforeAll } from 'vitest';
import { readFileSync } from 'node:fs';
import { SimRunner } from '../src/core/runner';
import { elementosDeGeoms } from '../src/escenarios/elementos';
import { asegurarModelo } from '../src/modelos/descarga';
import { aV2, type EscenarioV2 } from '../src/escenarios/escenario';

describe('elementos del escenario', () => {
  beforeAll(async () => {
    for (const m of ['ur5e', 'robotiq_2f85']) await asegurarModelo(m);
  }, 300000);

  it('UR5e con pinza, mesa, cámara y piezas: cada geom con su elemento', async () => {
    const e = aV2(JSON.parse(readFileSync('escenarios/ur5e-pick-place.json', 'utf8'))) as EscenarioV2;
    e.sensores = [{ tipo: 'd435', pos: [1, 0, 1.4] }];
    const r = await SimRunner.create(e, 1);
    const el = elementosDeGeoms(r, e);
    const cuenta = new Map<string, number>();
    for (const k of el) cuenta.set(k ?? '—', (cuenta.get(k ?? '—') ?? 0) + 1);
    console.log([...cuenta].map(([k, n]) => `${k}: ${n}`).join(', '));
    const objetos = e.mundo.tipo !== 'predefinido' ? (e.mundo.objetos ?? []) : [];
    // cada modelo, el sensor y cada objeto tienen al menos un geom; los objetos, exactamente uno
    (e.modelos ?? []).forEach((_, i) => expect(cuenta.get(`m${i}`), `m${i}`).toBeGreaterThan(0));
    expect(cuenta.get('s0')).toBe(1);
    objetos.forEach((_, i) => expect(cuenta.get(`o${i}`), `o${i}`).toBe(1));
    // lo que no es de ningún elemento: el suelo
    expect(cuenta.get('—')).toBeLessThanOrEqual(2);
    r.dispose();
  }, 120000);
});
