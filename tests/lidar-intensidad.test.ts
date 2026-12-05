// Hito 17 (no modelado en el 15): intensidad de los lidar 3D (reflectividad y distancia) y doble retorno en bordes.
// Modelo de error: I = 255·ρ·(r_ref/r)² (saturada en 255), con un 5 % de ruido multiplicativo, entera; ρ es la
// luminancia del color del geom. Retornos: tres sub-rayos por haz en su divergencia; ecos a > 0,3 m, distintos.
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { Lidar3D, type Lidar3DSpec } from '../src/core/sensors';
import { Rng } from '../src/core/rng';

const escena = (paredes: string) => `<mujoco><option timestep="0.002" gravity="0 0 0"/><worldbody>
  <body name="soporte" pos="0 0 1"><site name="lidar"/><geom type="sphere" size="0.01" contype="0" conaffinity="0"/></body>
  ${paredes}</worldbody></mujoco>`;

const spec = (o: Partial<Lidar3DSpec> = {}): Lidar3DSpec => ({
  site: 'lidar', body: 'soporte', rate: 10, columnas: 720, canales: [-0.05, 0, 0.05], rangeMin: 0.3, rangeMax: 50, sigma: 0.0, dropout: 0, resolution: 0, rangoReferencia: 2, ...o,
});

async function vuelta(xml: string, sp: Lidar3DSpec) {
  const s = await Sim.fromXml(xml);
  const l = new Lidar3D(sp, new Rng(7));
  let n = null;
  while (!n) {
    s.step(1);
    n = l.poll(s);
  }
  s.dispose();
  return n.value;
}

describe('lidar 3D: intensidad y retornos', () => {
  it('la intensidad sigue la reflectividad (blanco frente a gris oscuro) y cae con 1/r²', async () => {
    // blanco a 4 m en +x, gris (ρ = 0,2) a 4 m en −x, blanco a 8 m en +y
    const n = await vuelta(
      escena(`<geom type="box" pos="4 0 1" size="0.05 2 2" rgba="1 1 1 1"/><geom type="box" pos="-4 0 1" size="0.05 2 2" rgba="0.2 0.2 0.2 1"/>
        <geom type="box" pos="0 8 1" size="2 0.05 2" rgba="1 1 1 1"/>`),
      spec(),
    );
    const media = (f: (x: number, y: number) => boolean) => {
      const v: number[] = [];
      for (let i = 0; i < n.canal.length; i++) if (Number.isFinite(n.xyz[3 * i]) && f(n.xyz[3 * i], n.xyz[3 * i + 1])) v.push(n.intensidad[i]);
      return v.reduce((a, b) => a + b, 0) / v.length;
    };
    // solo cerca del centro de cada pared (incidencia casi normal y distancia casi la nominal)
    const blanco4 = media((x, y) => x > 3.9 && Math.abs(y) < 0.3);
    const gris4 = media((x, y) => x < -3.9 && Math.abs(y) < 0.3);
    const blanco8 = media((x, y) => y > 7.9 && Math.abs(x) < 0.5);
    console.log(`intensidad media: blanco a 4 m ${blanco4.toFixed(1)}, gris a 4 m ${gris4.toFixed(1)}, blanco a 8 m ${blanco8.toFixed(1)} (esperado ${(255 * 0.25).toFixed(1)}, ${(255 * 0.25 * 0.2).toFixed(1)}, ${(255 * 0.0625).toFixed(1)})`);
    expect(blanco4 / gris4).toBeCloseTo(5, 0); // la luminancia de 1 frente a 0,2
    expect(blanco4 / blanco8).toBeGreaterThan(3.6); // (8/4)² = 4
    expect(blanco4 / blanco8).toBeLessThan(4.4);
    expect(blanco4).toBeGreaterThan(255 * 0.25 * 0.95);
    expect(blanco4).toBeLessThan(255 * 0.25 * 1.05);
  });

  it('superficie lambertiana: una pared girada 60° devuelve la mitad (cos 60°)', async () => {
    // misma pared blanca a 4 m en +x, de frente y girada 60° alrededor de z
    const media = async (yaw: number) => {
      const n = await vuelta(escena(`<geom type="box" pos="4 0 1" size="0.05 2 2" euler="0 0 ${yaw}" rgba="1 1 1 1"/>`), spec());
      const v: number[] = [];
      for (let i = 0; i < n.canal.length; i++) if (Number.isFinite(n.xyz[3 * i]) && Math.abs(n.xyz[3 * i + 1]) < 0.15) v.push(n.intensidad[i]);
      return v.reduce((a, b) => a + b, 0) / v.length;
    };
    const [frente, girada] = [await media(0), await media(60)];
    console.log(`pared de frente ${frente.toFixed(1)}, girada 60° ${girada.toFixed(1)} (razón ${(girada / frente).toFixed(3)}, esperada 0,5)`);
    expect(girada / frente).toBeCloseTo(0.5, 1);
  });

  it('doble retorno: en el borde de una caja delante de una pared, el haz da dos ecos (caja y pared)', async () => {
    const xml = escena(`<geom type="box" pos="3 -0.5 1" size="0.05 0.5 1" rgba="1 1 1 1"/><geom type="box" pos="6 0 1" size="0.05 3 2" rgba="1 1 1 1"/>`);
    const columnas = 36000; // 0,01°: varios haces caen en el borde (la divergencia es de 3 mrad = 0,17°)
    const doble = await vuelta(xml, spec({ columnas, retorno: 'doble', canales: [0] }));
    const fuerte = await vuelta(xml, spec({ columnas, retorno: 'fuerte', canales: [0] }));
    // en doble retorno, 2 puntos por haz: el segundo, NaN salvo en los bordes
    let dobles = 0;
    for (let h = 0; h < columnas; h++) {
      const [a, b] = [2 * h, 2 * h + 1];
      if (Number.isFinite(doble.xyz[3 * a]) && Number.isFinite(doble.xyz[3 * b])) {
        const [ra, rb] = [Math.hypot(doble.xyz[3 * a], doble.xyz[3 * a + 1]), Math.hypot(doble.xyz[3 * b], doble.xyz[3 * b + 1])];
        expect(Math.abs(ra - rb)).toBeGreaterThan(0.3);
        dobles++;
      }
    }
    const puntosFuerte = Array.from({ length: columnas }, (_, h) => h).filter((h) => Number.isFinite(fuerte.xyz[3 * h])).length;
    console.log(`haces con dos ecos (borde de la caja a 3 m sobre la pared a 6 m): ${dobles}; en modo fuerte, un punto por haz (${puntosFuerte})`);
    // el borde de la caja (y = 0 a 3 m) lo cubren ~0,003 rad / (2π/36000) ≈ 17 haces de divergencia; y = −1, otros tantos
    expect(dobles).toBeGreaterThan(10);
    expect(dobles).toBeLessThan(60);
  });
});

describe('Ouster: reflectividad calibrada y luz ambiente', () => {
  it('la reflectividad no depende de la distancia (blanco a 4 y 8 m igual; gris, ρ = 0,2) y la luz ambiente es ρ·nivel con ruido de Poisson', async () => {
    const n = await vuelta(
      escena(`<geom type="box" pos="4 0 1" size="0.05 2 2" rgba="1 1 1 1"/><geom type="box" pos="-4 0 1" size="0.05 2 2" rgba="0.2 0.2 0.2 1"/>
        <geom type="box" pos="0 8 1" size="2 0.05 2" rgba="1 1 1 1"/>`),
      spec({ ouster: { ambiente: 400 }, columnas: 7200, canales: [-0.1, -0.05, 0, 0.05, 0.1] }),
    );
    const sel = (f: (x: number, y: number) => boolean, a: Uint16Array) => {
      const v: number[] = [];
      for (let i = 0; i < n.canal.length; i++) if (Number.isFinite(n.xyz[3 * i]) && f(n.xyz[3 * i], n.xyz[3 * i + 1])) v.push(a[i]);
      const m = v.reduce((x, y) => x + y, 0) / v.length;
      return { m, var: v.reduce((x, y) => x + (y - m) ** 2, 0) / (v.length - 1) };
    };
    const b4 = (x: number, y: number) => x > 3.9 && Math.abs(y) < 0.3;
    const g4 = (x: number, y: number) => x < -3.9 && Math.abs(y) < 0.3;
    const b8 = (x: number, y: number) => y > 7.9 && Math.abs(x) < 0.5;
    const [r4, rg, r8] = [sel(b4, n.reflectividad!), sel(g4, n.reflectividad!), sel(b8, n.reflectividad!)];
    const [a4, ag] = [sel(b4, n.ambiente!), sel(g4, n.ambiente!)];
    console.log(`reflectividad: blanco a 4 m ${r4.m.toFixed(1)}, a 8 m ${r8.m.toFixed(1)}, gris ${rg.m.toFixed(1)}; ambiente: blanco ${a4.m.toFixed(1)} (var ${a4.var.toFixed(1)}), gris ${ag.m.toFixed(1)} (var ${ag.var.toFixed(1)})`);
    expect(Math.abs(r4.m - 255)).toBeLessThan(5);
    expect(Math.abs(r8.m - r4.m)).toBeLessThan(5);
    expect(Math.abs(rg.m - 51)).toBeLessThan(2);
    expect(Math.abs(a4.m - 400)).toBeLessThan(5);
    expect(Math.abs(a4.var / 400 - 1)).toBeLessThan(0.15); // Poisson: varianza = media
    expect(Math.abs(ag.m - 80)).toBeLessThan(2);
  });

  it('el PointCloud2 del Ouster lleva reflectivity, ambient y range, como ouster-ros', async () => {
    const { encodePointCloud2 } = await import('../src/ros/msgs');
    const { CdrReader } = await import('../src/ros/cdr');
    const c = new CdrReader(encodePointCloud2({ stamp: { sec: 1, nanosec: 0 }, frame: 'os_lidar', xyz: new Float32Array([3, 4, 0]), canal: new Uint16Array([7]), intensidad: new Float32Array([90]), reflectividad: new Uint16Array([200]), ambiente: new Uint16Array([321]) }));
    c.i32();
    c.u32();
    c.str();
    c.u32();
    c.u32();
    const nc = c.u32();
    const campos = Array.from({ length: nc }, () => [c.str(), c.u32(), c.u8(), c.u32()] as [string, number, number, number]);
    expect(campos.map((f) => f[0])).toEqual(['x', 'y', 'z', 'intensity', 'ring', 'reflectivity', 'ambient', 'range']);
    c.u8();
    expect(c.u32()).toBe(28);
    c.u32();
    const largo = c.u32();
    const d = new DataView(Uint8Array.from({ length: largo }, () => c.u8()).buffer);
    expect([d.getUint16(18, true), d.getUint16(20, true), d.getUint32(24, true)]).toEqual([200, 321, 5000]); // 5 m en mm
  });
});
