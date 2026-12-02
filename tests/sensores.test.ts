// Estadística del ruido de cada sensor frente a su modelo, y geometría de lidar y cámara.
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { Rng } from '../src/core/rng';
import { InertialNoise } from '../src/core/noise';
import { Gps, Imu, Lidar, MarkerCamera, project } from '../src/core/sensors';
import { diffDriveRoom, imuBench } from '../src/core/scenes';

const mean = (x: number[]) => x.reduce((a, b) => a + b, 0) / x.length;
const std = (x: number[]) => {
  const m = mean(x);
  return Math.sqrt(x.reduce((a, b) => a + (b - m) ** 2, 0) / (x.length - 1));
};

describe('modelos de ruido', () => {
  it('ruido blanco: σ por muestra = densidad/√Δt', () => {
    const n = new InertialNoise({ white: 0.01, biasWalk: 0, biasInit: 0 }, new Rng(7), 1);
    const dt = 0.005;
    const xs = Array.from({ length: 40000 }, () => {
      const v = [0];
      n.apply(v, dt);
      return v[0];
    });
    expect(std(xs) / (0.01 / Math.sqrt(dt))).toBeCloseTo(1, 1);
    expect(Math.abs(mean(xs))).toBeLessThan((4 * 0.01) / Math.sqrt(dt) / Math.sqrt(xs.length));
  });

  it('paseo del sesgo: varianza = σ_b²·t (sobre 400 realizaciones)', () => {
    const sb = 0.002;
    const dt = 0.01;
    const T = 20;
    const finals = Array.from({ length: 400 }, (_, k) => {
      const n = new InertialNoise({ white: 0, biasWalk: sb, biasInit: 0 }, new Rng(1000 + k), 1);
      for (let i = 0; i < T / dt; i++) n.apply([0], dt);
      return n.bias[0];
    });
    const ratio = std(finals) ** 2 / (sb * sb * T);
    expect(ratio).toBeGreaterThan(0.8);
    expect(ratio).toBeLessThan(1.2);
  });

  it('misma semilla → mismas medidas; añadir un sensor no cambia el ruido de otro', () => {
    const a = new Rng(5).fork('imu');
    const b = new Rng(5).fork('imu');
    const c = new Rng(5);
    c.fork('lidar');
    const d = c.fork('imu');
    const s = [a.gauss(), a.gauss()];
    expect([b.gauss(), b.gauss()]).toEqual(s);
    expect([d.gauss(), d.gauss()]).toEqual(s);
  });
});

describe('IMU', () => {
  it('en reposo: acelerómetro ≈ +g ẑ, giróscopo ≈ 0 ± ruido + sesgo', async () => {
    const sim = await Sim.fromXml(imuBench());
    const imu = new Imu({ gyro: 'giro', accel: 'acel', rate: 200, gyroNoise: { white: 1e-3, biasWalk: 0, biasInit: 0 }, accelNoise: { white: 5e-3, biasWalk: 0, biasInit: 0 } }, new Rng(3));
    sim.step(500);
    const gz: number[] = [];
    const az: number[] = [];
    while (sim.time < 21) {
      sim.step();
      const m = imu.poll(sim);
      if (m) {
        gz.push(m.value.gyro[2]);
        az.push(m.value.accel[2]);
      }
    }
    expect(gz.length).toBeGreaterThan(3990);
    expect(Math.abs(mean(az) - 9.81)).toBeLessThan(0.01);
    expect(std(gz) / (1e-3 * Math.sqrt(200))).toBeCloseTo(1, 1);
    sim.dispose();
  });
});

describe('GPS', () => {
  it('el error correlado es estacionario con la σ configurada y la latencia se respeta', async () => {
    const sim = await Sim.fromXml(imuBench(0.01));
    const gps = new Gps({ pos: 'gps', rate: 10, sigmaH: 0, sigmaV: 0, tau: 2, sigmaBias: 1.5, latency: 0.2 }, new Rng(11));
    const ex: number[] = [];
    let lag = 0;
    while (sim.time < 3000) {
      sim.step();
      const m = gps.poll(sim);
      if (m) {
        ex.push(m.value[0]);
        lag = sim.time - m.stamp;
      }
    }
    expect(std(ex) / 1.5).toBeGreaterThan(0.9);
    expect(std(ex) / 1.5).toBeLessThan(1.1);
    expect(lag).toBeGreaterThanOrEqual(0.2 - 1e-9);
    sim.dispose();
  });
});

describe('lidar', () => {
  it('mide la distancia a la pared este (sin ruido) y el ruido tiene la σ configurada', async () => {
    const sim = await Sim.fromXml(diffDriveRoom());
    sim.step(250);
    const mk = (sigma: number) =>
      new Lidar({ site: 'lidar', body: 'robot', rate: 10, beams: 360, fov: 2 * Math.PI, layers: [0], rangeMin: 0.05, rangeMax: 12, sigma, dropout: 0, resolution: 0 }, new Rng(2));
    const scan = mk(0).poll(sim)!.value;
    // el haz central (ángulo 0, hacia +x) ve la pared este: x = 3,0 menos la posición del lidar
    const i0 = Math.round(-scan.angleMin / scan.angleInc);
    const lidarX = sim.sitePos('lidar')[0];
    expect(Math.abs(scan.ranges[i0] - (3.0 - lidarX))).toBeLessThan(1e-3);
    const noisy = mk(0.01).poll(sim)!.value;
    const err = Array.from(noisy.ranges).map((r, i) => r - scan.ranges[i]).filter(Number.isFinite);
    expect(std(err) / 0.01).toBeCloseTo(1, 1);
    sim.dispose();
  });
});

describe('cámara', () => {
  it('pinhole: un punto en el eje óptico cae en el centro; la distorsión barril acerca los bordes', () => {
    const c = { fx: 500, fy: 500, cx: 320, cy: 240, dist: [0, 0, 0, 0, 0] as [number, number, number, number, number] };
    expect(project(c, [0, 0, 2])).toEqual([320, 240]);
    const p = [0.6, 0, 1];
    const ideal = project(c, p)![0];
    const barril = project({ ...c, dist: [-0.2, 0, 0, 0, 0] }, p)![0];
    expect(ideal).toBe(620);
    expect(barril).toBeLessThan(ideal);
  });

  it('ve las dos marcas de la pared y el retardo se cumple; el rolling shutter desplaza la imagen al girar', async () => {
    const base = { site: 'camara', rate: 30, width: 640, height: 480, fx: 400, fy: 400, cx: 320, cy: 240, dist: [0, 0, 0, 0, 0] as [number, number, number, number, number], sigmaPx: 0, markers: ['marca_1', 'marca_2'] };
    const run = async (lineTime: number) => {
      const sim = await Sim.fromXml(diffDriveRoom());
      sim.step(250);
      const cam = new MarkerCamera({ ...base, lineTime, latency: 0.05 }, new Rng(1));
      sim.setCtrl('motor_izq', -6);
      sim.setCtrl('motor_der', 6); // gira a la izquierda: los puntos se mueven a la derecha en la imagen
      let last = null;
      let lag = 0;
      while (sim.time < 0.65) {
        sim.step();
        const m = cam.poll(sim);
        if (m) {
          last = m.value;
          lag = sim.time - m.stamp;
        }
      }
      sim.dispose();
      return { last: last!, lag };
    };
    const g = await run(0);
    expect(g.last.map((d) => d.name).sort()).toEqual(['marca_1', 'marca_2']);
    expect(g.lag).toBeGreaterThanOrEqual(0.05 - 1e-9);
    const r = await run(30e-6);
    const du = r.last[0].u - g.last.find((d) => d.name === r.last[0].name)!.u;
    expect(du).toBeGreaterThan(0.5); // a mitad de imagen la fila se expone ~7 ms tarde: el punto ya ha corrido
  });
});
