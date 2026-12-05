// Hito 17: barómetro y magnetómetro de la ZED 2. Modelos de error en src/core/ambientales.ts.
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { Rng } from '../src/core/rng';
import { Barometro, MagnetometroTerrestre, campoTierra, presionIsa } from '../src/core/ambientales';

const escena = (z: number, euler = '0 0 0') => `<mujoco><worldbody><body pos="0 0 ${z}" euler="${euler}"><site name="s"/><geom type="sphere" size="0.01"/></body></worldbody><option gravity="0 0 0"/></mujoco>`;

describe('sensores ambientales (ZED 2)', () => {
  it('barómetro: la media es la presión ISA a su altitud y el ruido, el de la ficha (σ = 10 Pa)', async () => {
    const s = await Sim.fromXml(escena(50));
    const b = new Barometro({ site: 's', hz: 25, sigma: 10, deriva: 0, altitudOrigen: 100 }, new Rng(1));
    const v: number[] = [];
    while (s.time < 200) {
      s.step(1);
      const x = b.poll(s);
      if (x) v.push(x.presion);
    }
    const m = v.reduce((a, c) => a + c, 0) / v.length;
    const sd = Math.sqrt(v.reduce((a, c) => a + (c - m) ** 2, 0) / (v.length - 1));
    console.log(`barómetro a 150 m: media ${m.toFixed(1)} Pa (ISA ${presionIsa(150).toFixed(1)}), σ ${sd.toFixed(2)} Pa (ficha 10), ${v.length} medidas`);
    expect(Math.abs(m - presionIsa(150))).toBeLessThan(1);
    expect(Math.abs(sd / 10 - 1)).toBeLessThan(0.05);
    // 1 m más arriba: unos 12 Pa menos
    expect(presionIsa(151) - presionIsa(150)).toBeCloseTo(-11.9, 0);
    s.dispose();
  });

  it('magnetómetro: mide el campo terrestre en su marco (gira con él), con su inclinación y su ruido', async () => {
    const spec = { site: 's', hz: 50, intensidad: 47e-6, inclinacion: (61 * Math.PI) / 180, declinacion: (1 * Math.PI) / 180, sigma: 0.3e-6, hierroDuro: 0 };
    const medir = async (euler: string) => {
      const s = await Sim.fromXml(escena(1, euler));
      const m = new MagnetometroTerrestre(spec, new Rng(2));
      const v: number[][] = [];
      while (s.time < 60) {
        s.step(1);
        const x = m.poll(s);
        if (x) v.push(x.campo);
      }
      s.dispose();
      const media = [0, 1, 2].map((i) => v.reduce((a, c) => a + c[i], 0) / v.length);
      const sd = Math.sqrt(v.reduce((a, c) => a + (c[0] - media[0]) ** 2, 0) / (v.length - 1));
      return { media, sd };
    };
    const quieto = await medir('0 0 0');
    const girado = await medir('0 0 90'); // 90° de guiñada: el norte (y del mundo) queda en −x del sensor
    const B = campoTierra(spec);
    const incl = (Math.atan2(-quieto.media[2], Math.hypot(quieto.media[0], quieto.media[1])) * 180) / Math.PI;
    console.log(`magnetómetro: |B| ${(Math.hypot(...quieto.media) * 1e6).toFixed(2)} µT (47), inclinación ${incl.toFixed(2)}° (61), σ ${(quieto.sd * 1e6).toFixed(3)} µT (0,3); girado 90°: x ${(girado.media[0] * 1e6).toFixed(2)} µT (esperado ${(B[1] * 1e6).toFixed(2)})`);
    expect(Math.abs(Math.hypot(...quieto.media) - 47e-6)).toBeLessThan(0.1e-6);
    expect(Math.abs(incl - 61)).toBeLessThan(0.2);
    expect(Math.abs(quieto.sd / 0.3e-6 - 1)).toBeLessThan(0.1);
    expect(Math.abs(girado.media[0] - B[1])).toBeLessThan(0.1e-6);
  });
});

describe('ZED 2 con barómetro y magnetómetro publicados', () => {
  it('con «publicar» en la ficha salen /zed/zed_node/atm_press (25 Hz) y /zed/zed_node/imu/mag (50 Hz); sin él, no', async () => {
    const { leerSensor } = await import('../src/sensores/catalogo');
    const { SensoresMontados, sensoresMjcf } = await import('../src/sensores/montaje');
    for (const publicar of [false, true]) {
      const ficha = await leerSensor('zed2');
      const p = ficha.parametros as Record<string, Record<string, unknown>>;
      p.barometro.publicar = publicar;
      p.magnetometro.publicar = publicar;
      const montajes = [{ ficha, site: 's', ns: '', nombre: 'zed' }];
      const s = await Sim.fromXml(`<mujoco><worldbody><body pos="0 0 1"><site name="s"/><geom type="sphere" size="0.01"/></body></worldbody><sensor>${sensoresMjcf(montajes)}</sensor></mujoco>`);
      const m = new SensoresMontados(s, montajes, new Rng(3));
      const n = new Map<string, number>();
      while (s.time < 2) {
        s.step(1);
        m.poll(s, (topic) => n.set(topic, (n.get(topic) ?? 0) + 1));
      }
      console.log(`publicar ${publicar}: ${[...n].map(([t, k]) => `${t} ${k}`).join(', ')}`);
      if (publicar) {
        expect(n.get('/zed/zed_node/atm_press')).toBeCloseTo(50, -1);
        expect(n.get('/zed/zed_node/imu/mag')).toBeCloseTo(100, -1);
      } else expect([...n.keys()]).toEqual(['/zed/zed_node/imu/data']);
      s.dispose();
    }
  });
});

describe('temperaturas de la ZED 2', () => {
  it('suben hacia su régimen con constante τ y su ruido; con «publicar», tres topics a 10 Hz', async () => {
    const { Termometro } = await import('../src/core/ambientales');
    const s = await Sim.fromXml(`<mujoco><option timestep="0.01"/><worldbody><geom type="sphere" size="0.01"/></worldbody></mujoco>`);
    const t = new Termometro({ hz: 10, ambiente: 25, subida: 12, tau: 300, sigma: 0.05 }, new Rng(5));
    const v: { t: number; T: number }[] = [];
    while (s.time < 900) {
      s.step(10);
      const x = t.poll(s);
      if (x) v.push({ t: x.stamp, T: x.temperatura });
    }
    const en = (t0: number) => v.filter((x) => Math.abs(x.t - t0) < 5).map((x) => x.T);
    const media = (a: number[]) => a.reduce((x, y) => x + y, 0) / a.length;
    const [T0, Ttau, Tfin] = [media(en(5)), media(en(300)), media(en(895))];
    // ruido: residuo frente a la curva verdadera
    const res = v.map((x) => x.T - (25 + 12 * (1 - Math.exp(-x.t / 300))));
    const sd = Math.sqrt(res.reduce((a, r) => a + r * r, 0) / res.length);
    console.log(`temperatura: ${T0.toFixed(2)} °C al encender, ${Ttau.toFixed(2)} a τ (esperado ${(25 + 12 * (1 - Math.exp(-1))).toFixed(2)}), ${Tfin.toFixed(2)} a 3τ; σ ${sd.toFixed(3)} °C`);
    expect(Math.abs(Ttau - (25 + 12 * (1 - Math.exp(-1))))).toBeLessThan(0.1);
    expect(Math.abs(sd / 0.05 - 1)).toBeLessThan(0.1);
    s.dispose();

    const { leerSensor } = await import('../src/sensores/catalogo');
    const { SensoresMontados, sensoresMjcf } = await import('../src/sensores/montaje');
    const ficha = await leerSensor('zed2');
    (ficha.parametros as Record<string, Record<string, unknown>>).temperatura.publicar = true;
    const montajes = [{ ficha, site: 's', ns: '', nombre: 'zed' }];
    const s2 = await Sim.fromXml(`<mujoco><worldbody><body pos="0 0 1"><site name="s"/><geom type="sphere" size="0.01"/></body></worldbody><sensor>${sensoresMjcf(montajes)}</sensor></mujoco>`);
    const m = new SensoresMontados(s2, montajes, new Rng(3));
    const n = new Map<string, number>();
    while (s2.time < 2) {
      s2.step(1);
      m.poll(s2, (topic) => n.set(topic, (n.get(topic) ?? 0) + 1));
    }
    for (const lado of ['imu', 'left', 'right']) expect(n.get(`/zed/zed_node/temperature/${lado}`), lado).toBeCloseTo(20, -1);
    s2.dispose();
  });
});
