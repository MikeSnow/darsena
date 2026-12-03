// Hito 10: cada escenario de escenarios/ es un test (así entran en `npm test` y en la comprobación diaria).
import { readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { describe, expect, it } from 'vitest';
import { correrEscenario, type Escenario } from '../src/control/escenario';

const dir = join(__dirname, '..', 'escenarios');
describe('escenarios', () => {
  for (const f of readdirSync(dir).filter((x) => x.endsWith('.json'))) {
    const e = JSON.parse(readFileSync(join(dir, f), 'utf8')) as Escenario;
    it(`${f}: ${e.nombre}`, async () => {
      const r = await correrEscenario(e);
      expect(r.ok, r.motivo).toBe(true);
    });
  }
});
