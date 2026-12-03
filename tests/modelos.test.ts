// Hito 12: biblioteca de modelos (UR5e de MuJoCo Menagerie), validador de inercias y añadir modelos propios.
import { describe, expect, it, beforeAll } from 'vitest';
import { existsSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { SimRunner } from '../src/core/runner';
import { Sim } from '../src/core/sim';
import { asegurarModelo } from '../src/modelos/descarga';
import { añadir } from '../src/modelos/anadir';
import { validarUrdf, valoresPropios } from '../src/modelos/validar';
import { parseUrdf, urdfToMjcf } from '../src/core/urdf';
import { cajaMalla, escribirStl, leerObj } from '../src/core/mallas';

/** Cinemática directa del UR5e con los parámetros DH que publica Universal Robots. */
function dhUr5e(q: number[]): [number, number, number] {
  const d = [0.1625, 0, 0, 0.1333, 0.0997, 0.0996];
  const a = [0, -0.425, -0.3922, 0, 0, 0];
  const al = [Math.PI / 2, 0, 0, Math.PI / 2, -Math.PI / 2, 0];
  let T = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  for (let i = 0; i < 6; i++) {
    const [ct, st, ca, sa] = [Math.cos(q[i]), Math.sin(q[i]), Math.cos(al[i]), Math.sin(al[i])];
    const A = [[ct, -st * ca, st * sa, a[i] * ct], [st, ct * ca, -ct * sa, a[i] * st], [0, sa, ca, d[i]], [0, 0, 0, 1]];
    T = T.map((r) => [0, 1, 2, 3].map((c) => r.reduce((s, x, k) => s + x * A[k][c], 0)));
  }
  return [T[0][3], T[1][3], T[2][3]];
}

/** Residuo de alinear dos nubes de puntos con un movimiento rígido (Kabsch, con rotación solo en z y traslación). */
function residuoAlineado(a: number[][], b: number[][]): number {
  // la base del UR5e puede ir girada en z según la convención (ROS gira 180° la base): se busca el mejor giro en z
  let mejor = Infinity;
  for (let k = 0; k < 3600; k++) {
    const th = (k / 3600) * 2 * Math.PI;
    const [c, s] = [Math.cos(th), Math.sin(th)];
    const r = b.map((p) => [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]]);
    const t = [0, 1, 2].map((i) => a.reduce((x, p, j) => x + p[i] - r[j][i], 0) / a.length);
    const e = Math.max(...a.map((p, j) => Math.hypot(p[0] - r[j][0] - t[0], p[1] - r[j][1] - t[1], p[2] - r[j][2] - t[2])));
    mejor = Math.min(mejor, e);
  }
  return mejor;
}

describe('biblioteca de modelos', () => {
  beforeAll(async () => {
    await asegurarModelo('ur5e'); // la primera vez (o en la CI) lo baja de MuJoCo Menagerie
  }, 120000);

  it('UR5e de Menagerie: carga, sigue sus consignas y su cinemática coincide con la DH publicada (< 1 mm)', async () => {
    const r = await SimRunner.create('modelo:ur5e', 1);
    const s = r.sim;
    expect([...s.actuadorDe.keys()]).toEqual(['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']);
    const muestras = [[0, -1.57, 1.57, -1.57, -1.57, 0], [0.5, -1.2, 1.0, -0.8, -1.4, 0.3], [-0.7, -2.0, 1.8, -1.1, 1.0, -0.5], [1.2, -0.6, 0.4, -2.2, 0.6, 1.1]];
    const sim: number[][] = [];
    for (const q of muestras) {
      r.setJointCommands(r.jointNames, q);
      r.step(1500); // 3 s
      r.jointNames.forEach((j, i) => expect(Math.abs(s.joint(j).q - q[i]), j).toBeLessThan(0.01));
      // la consigna se sigue: para la cinemática se usan las posiciones alcanzadas
      const qr = r.jointNames.map((j) => s.joint(j).q);
      const p = s.sitePos('attachment_site');
      const base = s.bodyPose('base').p;
      sim.push([p[0] - base[0], p[1] - base[1], p[2] - base[2]]);
      muestras[muestras.indexOf(q)] = qr;
    }
    const res = residuoAlineado(sim, muestras.map(dhUr5e));
    expect(res).toBeLessThan(0.001);
    r.dispose();
  });

  it('un URDF con inercias rotas: MuJoCo no lo compila; validado, compila y el robot se queda quieto', async () => {
    const roto = `<robot name="roto">
  <link name="base"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <link name="brazo"><inertial><origin xyz="0 0 0.2"/><mass value="1"/><inertia ixx="-0.01" iyy="0.02" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0 0.2"/><geometry><cylinder radius="0.03" length="0.4"/></geometry></collision></link>
  <link name="antebrazo"><inertial><origin xyz="0 0 0.15"/><mass value="0"/><inertia ixx="0.1" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0 0.15"/><geometry><box size="0.04 0.04 0.3"/></geometry></collision></link>
  <link name="mano"><inertial><mass value="0.3"/><inertia ixx="1e-12" iyy="1e-12" izz="1e-12" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><sphere radius="0.03"/></geometry></collision></link>
  <joint name="j1" type="revolute"><parent link="base"/><child link="brazo"/><origin xyz="0 0 0.05"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="50" velocity="2"/></joint>
  <joint name="j2" type="revolute"><parent link="brazo"/><child link="antebrazo"/><origin xyz="0 0 0.4"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="50" velocity="2"/></joint>
  <joint name="j3" type="fixed"><parent link="antebrazo"/><child link="mano"/><origin xyz="0 0 0.3"/></joint>
</robot>`;
    const escena = (urdf: string) => {
      const m = urdfToMjcf(parseUrdf(urdf), { basePos: [0, 0, 0.1] });
      return `<mujoco><compiler angle="radian"/><option timestep="0.002"/><worldbody><geom type="plane" size="2 2 0.1"/>${m.bodies}</worldbody><actuator>${m.actuators}</actuator></mujoco>`;
    };
    await expect(Sim.fromXml(escena(roto))).rejects.toThrow();
    const v = validarUrdf(roto);
    // brazo (no definida positiva), antebrazo (masa 0 y triangular), mano (diminuta)
    expect(v.avisos.filter((x) => /^(brazo|antebrazo|mano):/.test(x) && !x.includes('se sustituye')).length).toBe(4);
    expect(v.avisos).toContain('j1: sin amortiguamiento (<dynamics damping>)');
    for (const l of [...v.urdf.matchAll(/<inertia ixx="([^"]+)"[^>]*iyy="([^"]+)"[^>]*izz="([^"]+)"/g)]) {
      const [a, b, c] = valoresPropios([[+l[1], 0, 0], [0, +l[2], 0], [0, 0, +l[3]]]);
      expect(a).toBeGreaterThan(0);
      expect(a + b).toBeGreaterThanOrEqual(c);
    }
    const sim = await Sim.fromXml(escena(v.urdf));
    sim.step(2500); // 5 s, servos sujetando la postura inicial
    expect(Math.max(...Array.from(sim.qvel).map(Math.abs))).toBeLessThan(1e-3);
    expect(Array.from(sim.qpos).every(Number.isFinite)).toBe(true);
    sim.dispose();
  });

  it('OBJ: vértices, caras e índices negativos; polígonos en abanico', () => {
    const m = leerObj(new TextEncoder().encode('v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1/1 2/2 3/3 4/4\nf -4 -3 -2\n'));
    expect(m.vertices.length / 3).toBe(4);
    expect(Array.from(m.caras)).toEqual([0, 1, 2, 0, 2, 3, 0, 1, 2]);
  });

  it('añadir un modelo propio (URDF con mallas) da ficha, escenario y simulación en menos de 1 min', async () => {
    const dir = mkdtempSync(join(tmpdir(), 'darsena-modelo-'));
    writeFileSync(join(dir, 'pieza.stl'), escribirStl(cajaMalla(0.2, 0.1, 0.05)));
    writeFileSync(join(dir, 'pinza_prueba.urdf'), `<robot name="pinza_prueba">
  <link name="cuerpo"><inertial><mass value="0.5"/><inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><mesh filename="package://pinza_prueba/meshes/pieza.stl"/></geometry></collision></link>
</robot>`);
    const t0 = performance.now();
    const r = await añadir(dir, { id: 'prueba_test', categoria: 'objeto', licencia: 'CC0-1.0' });
    const s = (performance.now() - t0) / 1000;
    try {
      expect(s).toBeLessThan(60);
      expect(r.ficha.formato).toBe('urdf');
      expect(r.ficha.ficheros).toContain('pieza.stl');
      expect(r.ficha.avisos?.some((a) => a.includes('demasiado pequeña'))).toBe(true);
      expect(existsSync('escenarios/modelo-prueba_test.json')).toBe(true);
    } finally {
      rmSync('modelos/prueba_test', { recursive: true, force: true });
      rmSync('escenarios/modelo-prueba_test.json', { force: true });
      rmSync(dir, { recursive: true, force: true });
    }
  });
});
