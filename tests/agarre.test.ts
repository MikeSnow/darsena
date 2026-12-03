// Hito 17: la pinza Robotiq 2F-85 (Menagerie) sujeta una pieza 60 s sin vibrar (< 1 mm) ni penetrarla (< 1 mm):
// lo que en Gazebo suele temblar o atravesarse.
import { describe, expect, it, beforeAll } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { dls } from '../src/core/espacio/servicio';
import { asegurarModelo } from '../src/modelos/descarga';
import type { EscenarioV2 } from '../src/escenarios/escenario';

/** Pieza de 4 cm (80 g) entre los dedos abiertos, sobre un pedestal; el UR5e en su postura de casa. */
const escenario = (): EscenarioV2 => ({
  version: 2,
  nombre: 'agarre',
  categoria: 'terrestre',
  mundo: {
    tipo: 'terrestre',
    objetos: [
      // más estrecho que la pieza: los dedos la cogen por debajo de su cara de arriba; la pieza, 8 mm por debajo del
      // centro de las almohadillas (si entra más, toca el mecanismo de los dedos, como en la pinza real)
      { nombre: 'pedestal', tipo: 'box', tamano: [0.012, 0.012, 0.1685], pos: [-0.492, -0.134, 0.1685] },
      { nombre: 'pieza', tipo: 'box', tamano: [0.02, 0.02, 0.02], pos: [-0.492, -0.134, 0.358], masa: 0.08, color: [0.85, 0.25, 0.2, 1] },
    ],
  },
  modelos: [{ id: 'ur5e_robotiq' }],
});

describe('agarre', () => {
  beforeAll(async () => {
    for (const m of ['ur5e', 'robotiq_2f85']) await asegurarModelo(m);
  }, 300000);

  it('la Robotiq sujeta una pieza 60 s: sin vibración (< 1 mm) ni penetración (< 1 mm)', async () => {
    const r = await SimRunner.create(escenario(), 1);
    const s = r.sim;
    const brazo = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'];
    const casa = [0, -1.5708, 1.5708, -1.5708, -1.5708, 0];
    r.step(500); // 1 s: todo asentado
    r.setJointCommands([...brazo, 'robotiq_85_left_knuckle_joint'], [...casa, 0.8]);
    r.step(750); // cerrar
    // levantar 15 cm en vertical: velocidades articulares del jacobiano del efector (mínimos cuadrados amortiguados)
    const dofs = brazo.map((j) => s.joints.get(j)!.dof);
    const q = brazo.map((j) => s.joint(j).q);
    for (let k = 0; k < 1500; k++) {
      if (k % 10 === 0) {
        const { jacp, jacr } = s.jacSite('attachment_site');
        const nv = jacp.length / 3;
        const J = [0, 1, 2, 3, 4, 5].map((f) => dofs.map((d) => (f < 3 ? jacp[f * nv + d] : jacr[(f - 3) * nv + d])));
        const dq = dls(J, [0, 0, 0.05, 0, 0, 0], 0.01); // 5 cm/s hacia arriba, sin girar
        for (let i = 0; i < 6; i++) q[i] += dq[i] * 10 * s.dt;
        r.setJointCommands([...brazo, 'robotiq_85_left_knuckle_joint'], [...q, 0.8]);
      }
      r.step(1);
    }
    r.step(500);
    const z0 = s.bodyPose('pieza_cuerpo').p[2];
    expect(z0).toBeGreaterThan(0.358 + 0.05); // la pieza ha subido con la pinza
    // 60 s sujetándola: posición de la pieza en el marco de la base de la pinza, y contactos de la pieza
    const pieza = s.bodies.get('pieza_cuerpo')!;
    const geomPieza = (s.model as unknown as { body_geomadr: Int32Array }).body_geomadr[pieza];
    const rel: number[][] = [];
    let penetracion = 0;
    for (let k = 0; k < 30000; k++) {
      r.step(1);
      if (k % 50 === 0) {
        const b = s.bodyPose('g_base');
        const p = s.bodyPose('pieza_cuerpo').p;
        const [w, x, y, z] = b.q;
        const R = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
        const d = [p[0] - b.p[0], p[1] - b.p[1], p[2] - b.p[2]];
        rel.push([0, 1, 2].map((c) => R[c] * d[0] + R[3 + c] * d[1] + R[6 + c] * d[2]));
        for (const c of s.contactos()) if (c.g1 === geomPieza || c.g2 === geomPieza) penetracion = Math.max(penetracion, -c.dist);
      }
    }
    const desv = Math.max(...[0, 1, 2].map((i) => Math.max(...rel.map((p) => p[i])) - Math.min(...rel.map((p) => p[i]))));
    console.log(`pieza en la pinza 60 s: se mueve ${(desv * 1000).toFixed(3)} mm (pico a pico); penetración máxima ${(penetracion * 1000).toFixed(3)} mm; subió ${((z0 - 0.358) * 100).toFixed(1)} cm`);
    expect(desv).toBeLessThan(0.001);
    expect(penetracion).toBeLessThan(0.001);
    r.dispose();
  }, 300000);
});
