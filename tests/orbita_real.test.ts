// Hito 7: escena orbita_real (objetivo con J2, arrastre y radiación; caza con propelente, fallos y sensores).
import { describe, expect, it } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { EMPUJE } from '../src/core/rpo';
import { G0, MU, RE } from '../src/core/espacio/orbita';
import { ISP_CO2, RUEDA_VEL_MAX } from '../src/core/espacio/laboratorio';
import { leerFallo } from '../src/core/fallos';
import { dot, qangulo, qrot, Q } from '../src/core/espacio/vec';
import { STAR_TRACKER } from '../src/core/espacio/sensores';
import { CdrReader } from '../src/ros/cdr';

const correr = (r: SimRunner, segundos: number, cada?: () => void) => {
  const n = Math.round(segundos / r.sim.dt);
  for (let k = 0; k < n; k++) {
    cada?.();
    r.step(1);
  }
};

describe('escena orbita_real', () => {
  it('en deriva libre a 3 m sigue casi a CW (a 3 m la no linealidad y J2 diferencial son sub-milimétricas)', async () => {
    const real = await SimRunner.create('orbita_real', 1);
    const cw = await SimRunner.create('orbita_rpo', 1);
    // un empujón igual en las dos (1 s, +x del caza) y 10 min de deriva libre
    for (const r of [real, cw]) {
      r.setRosValves(0b1100);
      correr(r, 1);
      r.setRosValves(0);
      correr(r, 600, () => r.setRosValves(0));
    }
    const a = real.sim.bodyPose('caza').p;
    const b = cw.sim.bodyPose('caza').p;
    // la diferencia es la de una órbita casi circular (e = 0,0005) frente a una circular, más el arrastre
    // diferencial: unos cm tras 10 min. Lo importante: el mismo orden de magnitud que la deriva.
    const d = Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    const recorrido = Math.hypot(b[0], b[1] + 3, b[2]);
    expect(recorrido).toBeGreaterThan(1); // el empujón lo ha movido de verdad
    expect(d).toBeLessThan(0.2 * recorrido);
    real.dispose();
    cw.dispose();
  });

  it('las válvulas gastan propelente: ṁ = F/(Isp·g0) por válvula, y sin propelente no empujan', async () => {
    const r = await SimRunner.create('orbita_real', 1);
    const e = r.lab!.espacio!;
    const p0 = e.propelente;
    const m0 = r.lab!.masaCaza;
    correr(r, 10, () => r.setRosValves(0b0011)); // dos válvulas (−x del caza: se aleja del objetivo), 10 s
    const esperado = (2 * EMPUJE * 10) / (ISP_CO2 * G0);
    expect((p0 - e.propelente) / esperado).toBeCloseTo(1, 2);
    expect(m0 - r.lab!.masaCaza).toBeCloseTo(p0 - e.propelente, 9);
    expect(e.dv).toBeGreaterThan((2 * EMPUJE * 10) / m0 * 0.99);
    // vaciar el depósito: las válvulas ya no empujan. Solo queda la dinámica relativa: a 2,7 m/s, la
    // aceleración de Coriolis del marco LVLH (2n·v ≈ 6·10⁻³ m/s²), frente a los 0,27 m/s² del empuje
    e.propelente = 0;
    correr(r, 0.04, () => r.setRosValves(0b0011)); // los sensores de MuJoCo van un paso por detrás
    const v0 = r.sim.sensor('vel_caza');
    correr(r, 2, () => r.setRosValves(0b0011));
    const v1 = r.sim.sensor('vel_caza');
    expect(r.lab!.mascaraEfectiva).toBe(0);
    const a = Math.hypot(v1[0] - v0[0], v1[1] - v0[1]) / 2;
    expect(a).toBeLessThan(0.01);
    expect(a).toBeGreaterThan(0.004); // Coriolis, no cero
    r.dispose();
  });

  it('el giróscopo mide el giro inercial: en reposo en LVLH, n = 1,13·10⁻³ rad/s en el eje normal a la órbita', async () => {
    const r = await SimRunner.create('orbita_real', 1);
    const g = r.lab!.espacio!.giroMarco();
    const n = Math.sqrt(MU / (RE + 400e3) ** 3);
    expect(g[2] / n).toBeCloseTo(1, 2);
    expect(Math.hypot(g[0], g[1])).toBeLessThan(0.01 * n);
    r.dispose();
  });

  it('el star tracker mide la actitud inercial con segundos de arco (o se calla si el Sol le deslumbra)', async () => {
    const r = await SimRunner.create('orbita_real', 1);
    const errores: number[] = [];
    r.ros = {
      async publish(topic, _t, payload) {
        if (topic !== '/caza/star_tracker') return true;
        const c = new CdrReader(payload);
        c.i32();
        c.u32();
        c.str();
        const [x, y, z, w] = [c.f64(), c.f64(), c.f64(), c.f64()];
        const q: Q = [w, x, y, z];
        errores.push(qangulo(q, r.lab!.espacio!.actitud().qI));
        return true;
      },
    };
    // ¿ve estrellas? el eje de visión es +z del caza (= normal a la órbita al empezar): ángulo con el Sol
    const e = r.lab!.espacio!;
    const zCaza = qrot(e.actitud().qL, [0, 0, 1]);
    const angSol = Math.acos(dot(zCaza, e.luz().sol));
    correr(r, 20);
    if (angSol > STAR_TRACKER.exclusionSol + 0.05) {
      const rms = Math.sqrt(errores.reduce((a, b) => a + b * b, 0) / errores.length);
      expect(rms).toBeLessThan((60 / 3600) * (Math.PI / 180)); // < 1′ (5″ y 40″ por eje)
      expect(errores.length).toBeGreaterThan(95); // 5 Hz durante 20 s
    } else expect(errores.length).toBe(0);
    r.dispose();
  });

  it('fallos: válvula atascada abierta, rueda parada y sensor perdido; programados en tiempo simulado', async () => {
    const r = await SimRunner.create('orbita_real', 1);
    expect(r.inyectarFallo('en 1 valvula 2 abierta')).toBeNull();
    expect(r.inyectarFallo('en 1 rueda parada')).toBeNull();
    expect(r.inyectarFallo('en 1 sensor gnss perdido')).toBeNull();
    expect(r.inyectarFallo('valvula dos abierta')).toMatch(/no reconocido/);
    const topics = new Set<string>();
    r.ros = {
      async publish(topic, _t, _p, stamp) {
        if (Number(stamp) / 1e9 > 2.5) topics.add(topic);
        return true;
      },
    };
    correr(r, 0.5, () => r.setRosValves(0));
    expect(r.lab!.mascaraEfectiva).toBe(0);
    correr(r, 4, () => {
      r.setRosValves(0);
      r.setRosWheel(0.02);
    });
    expect(r.lab!.mascaraEfectiva).toBe(1 << 2);
    expect(r.sim.ctrl[r.sim.actuators.get('rueda')!]).toBe(0);
    expect(topics.has('/caza/gnss')).toBe(false);
    expect(topics.has('/caza/imu')).toBe(true);
    expect(leerFallo('en 30 imu sesgo z 0.01')).toEqual({ t: 30, fallo: { tipo: 'sesgo_imu', eje: 2, valor: 0.01 } });
    r.dispose();
  });

  it('la rueda se satura a su velocidad máxima', async () => {
    const r = await SimRunner.create('orbita_real', 1);
    correr(r, 40, () => r.setRosWheel(0.02));
    const w = r.sim.sensor('vel_rueda')[0];
    expect(w).toBeLessThan(RUEDA_VEL_MAX * 1.02);
    expect(w).toBeGreaterThan(RUEDA_VEL_MAX * 0.9);
    r.dispose();
  });

  it('repetible bit a bit con la misma semilla', async () => {
    const huella = async () => {
      const r = await SimRunner.create('orbita_real', 3);
      correr(r, 30, () => r.setRosValves(r.sim.time < 2 ? 0b1100 : 0));
      const h = r.sim.hash();
      r.dispose();
      return h;
    };
    expect(await huella()).toBe(await huella());
  });
});
