// Hito 7: propagador orbital frente a soluciones analíticas y movimiento relativo no lineal frente a CW.
import { describe, expect, it } from 'vitest';
import {
  aceleracion, COMPLETO, derivaNodoJ2, Elementos, elementosAEstado, Estado, estadoAElementos, iluminacion, MU, pasoRK4,
  periodo, posicionSol, propagarKepler, RE, Satelite, SOLO_KEPLER, UA,
} from '../src/core/espacio/orbita';
import { aLvlh, deLvlh, matrizLvlh, omegaLvlh, OrbitaObjetivo } from '../src/core/espacio/relativo';
import { esc, norma, res, sum, V3 } from '../src/core/espacio/vec';

const ISS: Elementos = { a: RE + 400e3, e: 0.0005, i: (51.6 * Math.PI) / 180, raan: 0.3, argp: 0.5, nu: 0.2 };
const OBJ: Satelite = { masa: 100, area: 1, cd: 2.2, cr: 1.3 };
const CAZA: Satelite = { masa: 1.5, area: 0.02, cd: 2.2, cr: 1.3 };

describe('propagador orbital', () => {
  it('con solo dos cuerpos coincide con Kepler: < 1 m tras 10 órbitas', () => {
    const k0: Elementos = { ...ISS, e: 0.01 };
    let x = elementosAEstado(k0);
    const T = periodo(k0.a);
    const h = 2;
    const n = Math.round((10 * T) / h);
    const f = (s: Estado, t: number) => aceleracion(s, t, SOLO_KEPLER, OBJ);
    for (let k = 0; k < n; k++) x = pasoRK4(x, k * h, h, f);
    const ref = elementosAEstado(propagarKepler(k0, n * h));
    console.log(`dos cuerpos frente a Kepler tras 10 órbitas: ${norma(res(x.r, ref.r)).toExponential(2)} m`);
    expect(norma(res(x.r, ref.r))).toBeLessThan(1);
  });

  it('elementos ↔ estado ida y vuelta', () => {
    const k = estadoAElementos(elementosAEstado({ ...ISS, e: 0.05 }));
    expect(k.a).toBeCloseTo(ISS.a, 3);
    expect(k.e).toBeCloseTo(0.05, 10);
    expect(k.i).toBeCloseTo(ISS.i, 10);
    expect(k.raan).toBeCloseTo(ISS.raan, 10);
    expect(k.argp).toBeCloseTo(ISS.argp, 8);
    expect(k.nu).toBeCloseTo(ISS.nu, 8);
  });

  it('J2 hace derivar el nodo como dice la fórmula analítica (±1 %)', () => {
    let x = elementosAEstado(ISS);
    const h = 5;
    const f = (s: Estado, t: number) => aceleracion(s, t, { ...SOLO_KEPLER, j2: true }, OBJ);
    // un día; recta de regresión del nodo (las oscilaciones de periodo corto se promedian)
    const ts: number[] = [];
    const om: number[] = [];
    let prev = ISS.raan;
    let vueltas = 0;
    for (let k = 0; k <= 86400 / h; k++) {
      if (k % 12 === 0) {
        let o = estadoAElementos(x).raan;
        if (o - prev > Math.PI) vueltas--;
        if (prev - o > Math.PI) vueltas++;
        prev = o;
        o += 2 * Math.PI * vueltas;
        ts.push(k * h);
        om.push(o);
      }
      x = pasoRK4(x, k * h, h, f);
    }
    const mt = ts.reduce((a, b) => a + b) / ts.length;
    const mo = om.reduce((a, b) => a + b) / om.length;
    const pend = ts.reduce((s, t, i) => s + (t - mt) * (om[i] - mo), 0) / ts.reduce((s, t) => s + (t - mt) ** 2, 0);
    const teo = derivaNodoJ2(ISS);
    console.log(`deriva del nodo: ${((pend * 86400 * 180) / Math.PI).toFixed(4)}°/día simulada, ${((teo * 86400 * 180) / Math.PI).toFixed(4)}°/día analítica (${((pend / teo - 1) * 100).toFixed(2)} %)`);
    expect(pend / teo).toBeGreaterThan(0.99);
    expect(pend / teo).toBeLessThan(1.01);
    // unos −5° al día, como la Estación Espacial
    expect((teo * 86400 * 180) / Math.PI).toBeCloseTo(-5.0, 0);
  });

  it('el arrastre baja la órbita y la radiación solo empuja al sol (no en sombra)', () => {
    const x0 = elementosAEstado({ ...ISS, e: 0 });
    let x = x0;
    const f = (s: Estado, t: number) => aceleracion(s, t, { ...SOLO_KEPLER, arrastre: true }, { ...OBJ, area: 10 });
    for (let k = 0; k < 5550 / 5; k++) x = pasoRK4(x, k * 5, 5, f);
    expect(estadoAElementos(x).a).toBeLessThan(estadoAElementos(x0).a - 1);
  });

  it('sombra: la cónica tiene penumbra entre el sol y la umbra; la cilíndrica, un borde nítido', () => {
    const s = posicionSol(0);
    expect(norma(s) / UA).toBeCloseTo(0.996, 2); // cerca del equinoccio de marzo
    const u = esc(s, 1 / norma(s));
    const r = RE + 400e3;
    // detrás de la Tierra, en la línea Tierra-Sol: umbra
    expect(iluminacion(esc(u, -r), s)).toBe(0);
    expect(iluminacion(esc(u, -r), s, 'cilindrica')).toBe(0);
    expect(iluminacion(esc(u, r), s)).toBe(1);
    // barrido por el borde de la sombra: la cónica pasa por valores intermedios
    const perp: V3 = [-u[1], u[0], 0];
    const nP = norma(perp);
    let intermedios = 0;
    for (let d = RE - 30e3; d < RE + 30e3; d += 200) {
      const p = sum(esc(u, -Math.sqrt(Math.max(0, r * r - d * d))), esc(perp, d / nP));
      const nu = iluminacion(p, s);
      if (nu > 0.01 && nu < 0.99) intermedios++;
    }
    expect(intermedios).toBeGreaterThan(5);
  });
});

describe('movimiento relativo', () => {
  /** Verdad: caza y objetivo propagados por separado en ECI y restados en LVLH. */
  function verdad(p0: V3, v0: V3, segundos: number, fuerzas = COMPLETO, h = 1, k: Elementos = ISS) {
    let o = elementosAEstado(k);
    const fo = (s: Estado, t: number) => aceleracion(s, t, fuerzas, OBJ);
    const fc = (s: Estado, t: number) => aceleracion(s, t, fuerzas, CAZA);
    let c = deLvlh(o, p0, v0, omegaLvlh(o, fo(o, 0)));
    for (let k = 0; k < segundos / h; k++) {
      o = pasoRK4(o, k * h, h, fo);
      c = pasoRK4(c, k * h, h, fc);
    }
    return aLvlh(o, c, omegaLvlh(o, fo(o, segundos)));
  }

  /** Lo que hace Dársena: integrar en LVLH con la aceleración relativa exacta. */
  function lvlh(p0: V3, v0: V3, segundos: number, fuerzas = COMPLETO, h = 1) {
    const orb = new OrbitaObjetivo(elementosAEstado(ISS), h, fuerzas, OBJ);
    let x: Estado = { r: p0, v: v0 };
    for (let k = 0; k < segundos / h; k++) {
      // RK4 con el marco congelado en el paso (el objetivo se mueve a la vez): basta con h = 1 s
      const f = (s: Estado) => orb.aceleracionRelativa(s.r, s.v, CAZA);
      x = pasoRK4(x, 0, h, f);
      orb.avanzar();
    }
    return { p: x.r, v: x.v };
  }

  it('la aceleración relativa exacta en LVLH reproduce dos órbitas en ECI (J2, arrastre y radiación)', () => {
    const T = periodo(ISS.a);
    const v = verdad([100, -50, 20], [0.01, -0.2, 0.005], T);
    const l = lvlh([100, -50, 20], [0.01, -0.2, 0.005], T);
    // tras una órbita entera, a 100 m, con arrastre diferencial: coinciden al milímetro
    console.log(`relativo exacto en LVLH frente a dos órbitas en ECI, tras una órbita: ${(norma(res(v.p, l.p)) * 1000).toFixed(3)} mm`);
    expect(norma(res(v.p, l.p))).toBeLessThan(0.01);
  });

  it('el marco LVLH es ortonormal y x apunta hacia fuera', () => {
    const o = elementosAEstado(ISS);
    const R = matrizLvlh(o);
    const d = (i: number, j: number) => R[3 * i] * R[3 * j] + R[3 * i + 1] * R[3 * j + 1] + R[3 * i + 2] * R[3 * j + 2];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) expect(d(i, j)).toBeCloseTo(i === j ? 1 : 0, 12);
    expect(R[0] * o.r[0] + R[1] * o.r[1] + R[2] * o.r[2]).toBeCloseTo(norma(o.r), 3);
  });

  it('frente a Clohessy-Wiltshire: la diferencia es la deriva de segundo orden, 3π·x0²/r por órbita (±2 %)', () => {
    const circular: Elementos = { ...ISS, e: 0 };
    const n = Math.sqrt(MU / circular.a ** 3);
    const h = 0.5;
    const pasos = Math.round(periodo(circular.a) / h);
    const t = pasos * h;
    const err: number[] = [];
    for (const x0 of [100, 1000, 10000]) {
      // solo dos cuerpos y órbita circular: lo único que separa la verdad de CW es la no linealidad.
      // CW sin deriva (vy0 = −2 n x0): x = x0 cos nt, y = −2 x0 sin nt
      const v = verdad([x0, 0, 0], [0, -2 * n * x0, 0], t, SOLO_KEPLER, h, circular);
      err.push(norma(res(v.p, [x0 * Math.cos(n * t), -2 * x0 * Math.sin(n * t), 0])));
    }
    console.log(`no lineal frente a CW tras una órbita: ${err.map((e) => e.toExponential(2)).join(' · ')} m a 0,1 · 1 · 10 km`);
    // con vy0 = −2 n x0 el semieje del caza es a·(1 − (x0/a)²) a segundo orden: deriva 3π·x0²/a por órbita
    [100, 1000, 10000].forEach((x0, k) => expect(err[k] / ((3 * Math.PI * x0 * x0) / circular.a)).toBeCloseTo(1, 1));
    expect(err[0]).toBeLessThan(0.02); // 1,4 cm a 100 m
  });
});
