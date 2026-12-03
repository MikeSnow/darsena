// Hito 7: entorno (campo magnético, hora sidérea) y estadística de los sensores espaciales.
import { describe, expect, it } from 'vitest';
import { Rng } from '../src/core/rng';
import { B0, campoMagnetico, gmst } from '../src/core/espacio/entorno';
import { elementosAEstado, RE } from '../src/core/espacio/orbita';
import { GNSS_ORBITAL, GnssOrbital, Magnetometro, MAGNETOMETRO, SENSOR_SOLAR, SensorSolar, STAR_TRACKER, StarTracker, anguloEntre } from '../src/core/espacio/sensores';
import { norma, qconj, qeje, qmul, unit, V3 } from '../src/core/espacio/vec';

const N = 20000;
const desv = (xs: number[]) => {
  const m = xs.reduce((a, b) => a + b, 0) / xs.length;
  return { media: m, sigma: Math.sqrt(xs.reduce((a, b) => a + (b - m) ** 2, 0) / (xs.length - 1)) };
};

describe('entorno', () => {
  it('la hora sidérea vuelve a su valor tras un día sidéreo (86 164,09 s)', () => {
    const a = gmst(1000);
    const b = gmst(1000 + 86164.0905);
    expect(Math.abs(Math.sin(a - b))).toBeLessThan(1e-6);
    expect(Math.abs(gmst(1000 + 43082) - a)).toBeGreaterThan(3); // medio día: media vuelta
  });

  it('campo magnético: unos 25 µT en el ecuador magnético a 400 km y el doble sobre los polos', () => {
    const r = RE + 400e3;
    let min = Infinity;
    let max = 0;
    // órbita polar: pasa por el ecuador y por los polos magnéticos (cerca)
    for (let k = 0; k < 360; k++) {
      const x = elementosAEstado({ a: r, e: 0, i: Math.PI / 2, raan: 0, argp: 0, nu: (k * Math.PI) / 180 });
      const b = norma(campoMagnetico(x.r, 0));
      min = Math.min(min, b);
      max = Math.max(max, b);
    }
    const ecuador = B0 * (RE / r) ** 3;
    expect(min / ecuador).toBeGreaterThan(0.98);
    expect(min / ecuador).toBeLessThan(1.1);
    expect(max / min).toBeGreaterThan(1.85);
    expect(max / min).toBeLessThan(2.01);
  });

  it('en el ecuador el campo apunta al norte (hacia +z), y sobre el polo norte, hacia abajo', () => {
    const r = RE + 400e3;
    const bEc = campoMagnetico([r, 0, 0], 0);
    expect(bEc[2]).toBeGreaterThan(0.9 * norma(bEc));
    const bN = campoMagnetico([0, 0, r], 0);
    expect(bN[2]).toBeLessThan(-0.9 * norma(bN));
  });
});

describe('sensores espaciales', () => {
  it('star tracker: 5″ en los ejes cruzados y 40″ en el de visión (±5 %), y ciego con el Sol cerca del eje', () => {
    const st = new StarTracker(STAR_TRACKER, new Rng(7));
    const q = qeje(unit([1, 2, 3]), 0.8);
    const err: V3[] = [];
    for (let k = 0; k < N; k++) {
      const m = st.medir(k / STAR_TRACKER.rate, q, [1, 0, 0])!;
      const d = qmul(qconj(q), m); // error en el marco del cuerpo
      err.push([2 * d[1], 2 * d[2], 2 * d[3]]);
    }
    const sx = desv(err.map((e) => e[0])).sigma / STAR_TRACKER.sigmaCruzado;
    const sy = desv(err.map((e) => e[1])).sigma / STAR_TRACKER.sigmaCruzado;
    const sz = desv(err.map((e) => e[2])).sigma / STAR_TRACKER.sigmaVision;
    for (const s of [sx, sy, sz]) expect(Math.abs(s - 1)).toBeLessThan(0.05);
    // el Sol a 20° del eje de visión: deslumbrado
    const sol: V3 = [Math.sin(0.35), 0, Math.cos(0.35)];
    expect(st.medir(N / STAR_TRACKER.rate, q, sol)).toBeNull();
  });

  it('sensor solar: error angular de 0,5° por eje (E[ángulo²] = 2σ², ±5 %); nada en sombra ni fuera de campo', () => {
    const ss = new SensorSolar(SENSOR_SOLAR, new Rng(3));
    const sol = unit([0.2, -0.3, 1]) as V3;
    const a2: number[] = [];
    for (let k = 0; k < N; k++) a2.push(anguloEntre(ss.medir(k / 10, sol, 1)!, sol) ** 2);
    const media = a2.reduce((a, b) => a + b, 0) / N;
    expect(Math.abs(media / (2 * SENSOR_SOLAR.sigma ** 2) - 1)).toBeLessThan(0.05);
    expect(ss.medir(N / 10, sol, 0.2)).toBeNull(); // penumbra profunda
    expect(ss.medir((N + 1) / 10, [1, 0, 0], 1)).toBeNull(); // a 90° del eje: fuera de campo
  });

  it('magnetómetro: sesgo constante y ruido de 100 nT', () => {
    const mg = new Magnetometro(MAGNETOMETRO, new Rng(11));
    const b: V3 = [2e-5, -1e-5, 3e-5];
    const e: number[][] = [[], [], []];
    for (let k = 0; k < N; k++) {
      const m = mg.medir(k / 10, b)!;
      for (let i = 0; i < 3; i++) e[i].push(m[i] - b[i]);
    }
    for (let i = 0; i < 3; i++) {
      const d = desv(e[i]);
      expect(Math.abs(d.media - mg.sesgo[i])).toBeLessThan(5 * MAGNETOMETRO.sigma / Math.sqrt(N));
      expect(Math.abs(d.sigma / MAGNETOMETRO.sigma - 1)).toBeLessThan(0.05);
    }
  });

  it('GNSS: 5 m y 5 cm/s por eje, entregado 0,2 s después con el sello de la medida', () => {
    const g = new GnssOrbital(GNSS_ORBITAL, new Rng(5));
    const r: V3 = [RE + 400e3, 0, 0];
    const v: V3 = [0, 7670, 0];
    const ep: number[] = [];
    const ev: number[] = [];
    let primera: number | null = null;
    for (let k = 0; k < N * 10; k++) {
      const t = k * 0.1;
      const o = g.medir(t, r, v);
      if (!o) continue;
      if (primera === null) primera = t;
      ep.push(o.r[0] - r[0]);
      ev.push(o.v[1] - v[1]);
      expect(t - o.stamp).toBeCloseTo(0.2, 6);
    }
    expect(primera).toBeCloseTo(0.2, 6);
    expect(Math.abs(desv(ep).sigma / GNSS_ORBITAL.sigmaPos - 1)).toBeLessThan(0.05);
    expect(Math.abs(desv(ev).sigma / GNSS_ORBITAL.sigmaVel - 1)).toBeLessThan(0.05);
  });
});
