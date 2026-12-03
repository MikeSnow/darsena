// Hito 17 (pendientes del 12): el validador detecta ejes de inercia cambiados y mallas de colisión pesadas.
import { describe, expect, it } from 'vitest';
import { validarMallas, validarUrdf } from '../src/modelos/validar';
import { parseUrdf, urdfToMjcf } from '../src/core/urdf';
import { Sim } from '../src/core/sim';
import { cilindroMalla, type Malla } from '../src/core/mallas';

/** Brazo de un eslabón: un cilindro de 2 kg, 0,6 m de largo en z y 4 cm de radio; inercia en el orden que se pida. */
const brazo = (ixx: number, iyy: number, izz: number) => `<robot name="r">
  <link name="base"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <link name="barra"><inertial><origin xyz="0 0 0.3"/><mass value="2"/><inertia ixx="${ixx}" iyy="${iyy}" izz="${izz}" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0 0.3"/><geometry><cylinder radius="0.04" length="0.6"/></geometry></collision></link>
  <joint name="j" type="revolute"><parent link="base"/><child link="barra"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="10" velocity="1"/><dynamics damping="0.1"/></joint>
</robot>`;

// cilindro largo en z: momento axial m·r²/2 = 0,0016; transversales m(3r² + l²)/12 = 0,0608
const [ax, tr] = [(2 * 0.04 ** 2) / 2, (2 * (3 * 0.04 ** 2 + 0.6 ** 2)) / 12];

describe('validador', () => {
  it('ejes de inercia cambiados: la barra es larga en z y su momento menor viene en x; se permuta', () => {
    const v = validarUrdf(brazo(ax, tr, tr));
    const aviso = v.avisos.find((a) => a.includes('ejes de inercia cambiados'));
    expect(aviso, v.avisos.join('\n')).toBeDefined();
    const i = /<link name="barra">[\s\S]*?<inertia ixx="([^"]+)" ixy="0" ixz="0" iyy="([^"]+)" iyz="0" izz="([^"]+)"/.exec(v.urdf)!;
    expect(Number(i[1])).toBeCloseTo(tr, 9);
    expect(Number(i[2])).toBeCloseTo(tr, 9);
    expect(Number(i[3])).toBeCloseTo(ax, 9);
  });

  it('con la inercia bien orientada no avisa', () => {
    expect(validarUrdf(brazo(tr, tr, ax)).avisos.filter((a) => a.includes('ejes'))).toEqual([]);
  });

  it('malla de colisión pesada: avisa y MuJoCo choca con su envolvente simplificada, que compila antes', async () => {
    const pesada = cilindroMalla(0.04, 0.6, 10000); // 40 000 caras
    const urdf = `<robot name="r"><link name="pieza"><inertial><mass value="1"/><inertia ixx="0.03" iyy="0.03" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial>
      <collision><geometry><mesh filename="pieza.stl"/></geometry></collision></link></robot>`;
    const mallas: Record<string, Malla> = { 'pieza.stl': pesada };
    const avisos = validarMallas(urdf, mallas);
    expect(avisos.length).toBe(1);
    console.log(avisos[0]);
    const m = urdfToMjcf(parseUrdf(urdf), { mallas, freeBase: true });
    expect(m.assets).toContain('maxhullvert="64"');
    const xml = (hull: boolean) => `<mujoco><asset>${hull ? m.assets : m.assets.replace(' maxhullvert="64"', '')}</asset><worldbody><geom type="plane" size="2 2 0.1"/>${m.bodies.replace('<body name="pieza" pos="0 0 0"', '<body name="pieza" pos="0 0 1"')}</worldbody></mujoco>`;
    const tiempo = async (hull: boolean) => {
      const t0 = performance.now();
      const s = await Sim.fromXml(xml(hull) + `<!-- ${hull} ${Math.random()} -->`); // sin caché: siempre compila
      const t = performance.now() - t0;
      const nv = (s.model as unknown as { mesh_graphadr: Int32Array; mesh_vertnum: Int32Array }).mesh_vertnum[0];
      s.dispose();
      return { t, nv };
    };
    const con = await tiempo(true);
    const sin = await tiempo(false);
    console.log(`compilar: con envolvente de 64 vértices ${con.t.toFixed(0)} ms, sin ella ${sin.t.toFixed(0)} ms`);
    expect(con.t).toBeLessThan(sin.t);
  });
});
