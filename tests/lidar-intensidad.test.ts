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
