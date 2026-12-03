// Hito 10: importación de mundos SDF sencillos (Gazebo) a MJCF.
import { describe, expect, it } from 'vitest';
import { escenaSdf, sdfAMjcf } from '../src/core/sdf';
import { cajaMalla } from '../src/core/mallas';
import { Sim } from '../src/core/sim';

const MUNDO = `<?xml version="1.0"?>
<sdf version="1.9">
  <world name="almacen">
    <model name="suelo"><static>true</static>
      <link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision></link>
    </model>
    <model name="mesa"><static>true</static><pose>1 0 0 0 0 0</pose>
      <link name="tablero"><pose>0 0 0.25 0 0 0</pose>
        <collision name="c"><geometry><box><size>1 1 0.5</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>1 1 0.5</size></box></geometry><material><diffuse>0.6 0.4 0.2 1</diffuse></material></visual>
      </link>
    </model>
    <model name="pelota"><pose>1 0 1 0 0 0</pose>
      <link name="l"><inertial><mass>0.5</mass></inertial>
        <collision name="c"><geometry><sphere><radius>0.1</radius></sphere></geometry></collision></link>
    </model>
    <model name="pieza"><static>true</static><pose>-1 0 0.05 0 0 0.5</pose>
      <link name="l"><collision name="c"><geometry><mesh><uri>model://pieza/meshes/pieza.stl</uri></mesh></geometry></collision></link>
    </model>
  </world>
</sdf>`;

describe('SDF', () => {
  it('importa los modelos: estáticos como geoms del mundo, sueltos como cuerpos libres, y mallas', () => {
    const m = sdfAMjcf(MUNDO, { 'pieza.stl': cajaMalla(0.2, 0.2, 0.1) });
    expect(m.modelos).toEqual(['suelo', 'mesa', 'pelota', 'pieza']);
    expect(m.worldbody).toContain('<body name="pelota_l"');
    expect(m.worldbody).toContain('type="mesh"');
    expect(m.assets).toContain('<mesh name="malla_sdf_0"');
  });

  it('la pelota cae y se queda sobre la mesa (a 0,6 m), con las poses compuestas bien', async () => {
    const sim = await Sim.fromXml(escenaSdf(MUNDO, { 'pieza.stl': cajaMalla(0.2, 0.2, 0.1) }));
    sim.step(1500); // 3 s
    const p = sim.bodyPose('pelota_l').p;
    expect(p[0]).toBeCloseTo(1, 2);
    expect(p[2]).toBeCloseTo(0.6, 2);
    sim.dispose();
  });
});
