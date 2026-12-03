// Hito 10: cada escenario de escenarios/ es un test (así entran en `npm test` y en la comprobación diaria).
// Antes se bajan los modelos de terceros que usen (MuJoCo Menagerie, GitHub), también los de los compuestos.
import { readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { beforeAll, describe, expect, it } from 'vitest';
import { correrEscenario, type Escenario } from '../src/control/escenario';
import { asegurarModelo, leerFichaDisco } from '../src/modelos/descarga';

const dir = join(__dirname, '..', 'escenarios');
const ficheros = readdirSync(dir).filter((x) => x.endsWith('.json'));
const escenarios = ficheros.map((f) => ({ f, e: JSON.parse(readFileSync(join(dir, f), 'utf8')) as Escenario & { modelos?: { id: string }[] } }));

describe('escenarios', () => {
  beforeAll(async () => {
    const ids = new Set<string>();
    const anadir = (id: string) => {
      if (ids.has(id)) return;
      ids.add(id);
      const c = leerFichaDisco(id).compuesto;
      if (c) [c.base, c.herramienta].forEach(anadir);
    };
    for (const { e } of escenarios) {
      for (const m of e.modelos ?? []) anadir(m.id);
      if (e.escena?.startsWith('modelo:')) anadir(e.escena.slice(7));
    }
    for (const id of ids) await asegurarModelo(id);
  }, 300000);

  for (const { f, e } of escenarios)
    it(`${f}: ${e.nombre}`, async () => {
      const r = await correrEscenario(e);
      expect(r.ok, r.motivo).toBe(true);
    });
});
