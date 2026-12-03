// Hito 15: sensores por hoja de datos. La estadística de cada uno frente a su hoja (varianza de Allan en las IMU),
// el catálogo completo y que un sensor nuevo de un tipo existente es solo un JSON.
import { describe, expect, it } from 'vitest';
import { readdirSync } from 'node:fs';
import { InertialNoise } from '../src/core/noise';
import { Rng } from '../src/core/rng';
import { desviacionAllan, tiemposLog } from '../src/core/allan';
import { convertir, imuDesdeParametros, leerSensor } from '../src/sensores/catalogo';

const GRADO = Math.PI / 180;

/**
 * ARW (σ de Allan a 1 s) y mínimo de la curva, simulando los 3 ejes `horas` a `hz` y promediando su varianza de
 * Allan (como se caracteriza una IMU real). 1000 h: el suelo de la BMI088 está en ~10⁴ s y hacen falta cientos de
 * agrupaciones de ese tamaño para estimarlo a ±5 %.
 */
function curvaAllan(noise: ConstructorParameters<typeof InertialNoise>[0], semilla: number, horas: number, hz: number, T0: number, T1: number) {
  const n = Math.round(horas * 3600 * hz);
  const r = new InertialNoise({ ...noise, biasInit: 0 }, new Rng(semilla), 3);
  const x = [new Float64Array(n), new Float64Array(n), new Float64Array(n)];
  const v = [0, 0, 0];
  for (let i = 0; i < n; i++) {
    v.fill(0);
    r.apply(v, 1 / hz);
    for (let k = 0; k < 3; k++) x[k][i] = v[k];
  }
  const curvas = x.map((e) => desviacionAllan(e, 1 / hz, tiemposLog(T0, T1, 12)));
  return curvas[0].map((p, i) => ({ T: p.T, adev: Math.sqrt(curvas.reduce((s, c) => s + c[i].adev ** 2, 0) / 3) }));
}

/**
 * ARW/VRW: la recta de pendiente −1/2 (ruido blanco) leída a T = 0,1 s, con 2 h a 100 Hz, donde no llega aún el
 * parpadeo; inestabilidad: el mínimo de la curva con 1000 h a 1 Hz.
 */
function allanDeEje(noise: ConstructorParameters<typeof InertialNoise>[0], semilla: number) {
  const corta = curvaAllan(noise, semilla, 2, 100, 0.1, 0.1);
  const larga = curvaAllan(noise, semilla + 100, 1000, 1, 1, 30000);
  const min = larga.reduce((a, b) => (b.adev < a.adev ? b : a));
  return { arw: corta[0].adev * Math.sqrt(corta[0].T), min: min.adev, Tmin: min.T };
}

describe('catálogo de sensores', () => {
  // también la IMU interna de la ZED 2 (hito 17), en parametros.imu de su ficha
  for (const id of ['bmi088', 'icm42688', 'zed2'])
    it(`${id}: la varianza de Allan da el ARW y la inestabilidad del sesgo de la hoja de datos (±10 %)`, async () => {
      const f = await leerSensor(id);
      const params = (f.tipo === 'imu' ? f.parametros : f.parametros.imu) as Record<string, unknown>;
      const p = params as { giro: Record<string, number>; acel: Record<string, number> };
      const spec = imuDesdeParametros(params);
      const g = allanDeEje(spec.gyroNoise, 1);
      const a = allanDeEje(spec.accelNoise, 2);
      const hoja = {
        arwG: p.giro.densidad_ruido_dps_rthz * GRADO,
        bG: (p.giro.inestabilidad_sesgo_dph * GRADO) / 3600,
        vrwA: p.acel.densidad_ruido_ug_rthz * 9.80665e-6,
        bA: p.acel.inestabilidad_sesgo_ug * 9.80665e-6,
      };
      console.log(
        `${id}: giro ARW ${((g.arw / GRADO) * 60).toFixed(4)} °/√h (hoja ${((hoja.arwG / GRADO) * 60).toFixed(4)}), ` +
          `inestabilidad ${((g.min / GRADO) * 3600).toFixed(2)} °/h a ${g.Tmin.toFixed(0)} s (hoja ${p.giro.inestabilidad_sesgo_dph}); ` +
          `acel VRW ${(a.arw / 9.80665e-6).toFixed(1)} µg/√Hz (hoja ${p.acel.densidad_ruido_ug_rthz}), inestabilidad ${(a.min / 9.80665e-6).toFixed(1)} µg (hoja ${p.acel.inestabilidad_sesgo_ug})`,
      );
      expect(Math.abs(g.arw / hoja.arwG - 1)).toBeLessThan(0.1);
      expect(Math.abs(g.min / hoja.bG - 1)).toBeLessThan(0.1);
      expect(Math.abs(a.arw / hoja.vrwA - 1)).toBeLessThan(0.1);
      expect(Math.abs(a.min / hoja.bA - 1)).toBeLessThan(0.1);
    });

  it('todas las fichas del catálogo se leen y se convierten a su modelo de error', async () => {
    const ids = readdirSync('sensores').filter((x) => x.endsWith('.json')).map((x) => x.slice(0, -5));
    expect(ids.length).toBeGreaterThanOrEqual(15);
    for (const id of ids) {
      const f = await leerSensor(id);
      expect(f.id, id).toBe(id);
      expect(() => convertir(f), id).not.toThrow();
      for (const t of f.ros.topics) expect(t.tipo, `${id} ${t.nombre}`).toMatch(/^[a-z0-9_]+\/msg\/[A-Z][A-Za-z0-9]*$/);
    }
  });
});

describe('contrato del driver real', () => {
  it('la D435 simulada publica lo mismo que realsense2_camera: topics, tipos, marcos y codificaciones', async () => {
    const { leerContrato, compararContrato, leerCabecera, marcosDeTf, informeContrato } = await import('../src/sensores/contrato');
    const { mensajesRgbd } = await import('../src/sensores/rgbd');
    const { rgbdDesdeParametros } = await import('../src/sensores/catalogo');
    const f = await leerSensor('d435');
    const { intr } = rgbdDesdeParametros(f.parametros);
    const n = intr.width * intr.height;
    const prof = new Float32Array(n).fill(1.234);
    prof[0] = NaN;
    const msgs = mensajesRgbd(f, intr, { stamp: 12.5, rgba: new Uint8Array(4 * n).fill(200), profundidad: prof, etiquetas: new Uint16Array(n) }, { tfEstaticas: true });
    const publicados = msgs.map((m) => {
      const imagen = m.tipo === 'sensor_msgs/msg/Image';
      const c = m.tipo === 'tf2_msgs/msg/TFMessage' ? {} : leerCabecera(m.payload, imagen);
      return { nombre: m.topic, tipo: m.tipo, ...c };
    });
    const tf = msgs.find((m) => m.topic === '/tf_static')!;
    const c = await leerContrato('realsense2_camera-d435');
    const r = compararContrato(c, publicados, marcosDeTf(tf.payload));
    console.log(informeContrato(c, r));
    expect(r.diferencias).toEqual([]);
    expect(r.marcosQueFaltan).toEqual([]);
    expect(r.ok).toBe(true);
    // la profundidad va en mm (16UC1): 1,234 m → 1234; sin medida → 0
    const p = msgs.find((m) => m.topic.endsWith('depth/image_rect_raw'))!.payload;
    const datos = new Uint16Array(p.slice(p.length - 2 * n).buffer);
    expect(datos[0]).toBe(0);
    expect(datos[1]).toBe(1234);
  });

  it('el comprobador detecta un topic que falta, un tipo, un marco o una codificación distintos', async () => {
    const { compararContrato } = await import('../src/sensores/contrato');
    const c = { driver: 'x', fuente: [], topics: [
      { nombre: '/a', tipo: 'sensor_msgs/msg/Image', frame_id: 'f', encoding: 'rgb8' },
      { nombre: '/b', tipo: 'sensor_msgs/msg/Imu' },
      { nombre: '/c', tipo: 'x/msg/Y', obligatorio: false, motivo: 'propio' }] };
    const r = compararContrato(c, [{ nombre: '/a', tipo: 'sensor_msgs/msg/Image', frame_id: 'g', encoding: 'rgba8' }, { nombre: '/d', tipo: 'std_msgs/msg/Bool' }]);
    expect(r.ok).toBe(false);
    expect(r.diferencias.map((d) => `${d.nombre} ${d.campo}`)).toEqual(['/a frame_id', '/a encoding', '/b topic']);
    expect(r.opcionalesQueFaltan).toEqual([{ nombre: '/c', motivo: 'propio' }]);
    expect(r.extra).toEqual(['/d']);
  });
});

describe('sensores del catálogo montados en un modelo', () => {
  it('el mástil (OS1-64, BMI088, F9P RTK) publica con los topics y marcos de sus drivers, sin código por sensor', async () => {
    const { SimRunner } = await import('../src/core/runner');
    const { leerContrato, compararContrato, leerCabecera } = await import('../src/sensores/contrato');
    const r = await SimRunner.create('modelo:mastil_sensores', 1);
    const vistos = new Map<string, { tipo: string; frame_id: string; n: number }>();
    const dds = (t: string) => t.replace(/::msg::dds_::/, '/msg/').replace(/_$/, '');
    (r as unknown as { ros: unknown }).ros = {
      publish: (topic: string, tipo: string, payload: Uint8Array) => {
        const v = vistos.get(topic);
        vistos.set(topic, { tipo: dds(tipo), frame_id: topic === '/clock' ? '' : leerCabecera(payload).frame_id, n: (v?.n ?? 0) + 1 });
        return Promise.resolve(true);
      },
    };
    r.step(1500); // 3 s
    const publicados = [...vistos].map(([nombre, v]) => ({ nombre, tipo: v.tipo, frame_id: v.frame_id }));
    const c = await leerContrato('ouster-ros-os1');
    expect(compararContrato(c, publicados).ok).toBe(true);
    // tasas de la hoja de datos: nube a 10 Hz, IMU interna a 100 Hz, BMI088 a 400 Hz, F9P con RTK a 10 Hz
    expect(vistos.get('/ouster/points')!.n).toBe(30);
    expect(vistos.get('/ouster/imu')!.n).toBeGreaterThanOrEqual(300);
    expect(vistos.get('/imu/data_raw')!.n).toBeGreaterThanOrEqual(1200);
    expect(vistos.get('/fix')!.n).toBeGreaterThanOrEqual(29);
    expect(vistos.has('/scan')).toBe(false);
    // el lidar ve las cajas (a 4 m, en +x) y no el propio mástil
    const nube = r.montados!.ultimas.get('/ouster/points')!.valor as { xyz: Float32Array };
    let caja = 0;
    for (let i = 0; i < nube.xyz.length; i += 3) {
      const [x, y, z] = [nube.xyz[i], nube.xyz[i + 1], nube.xyz[i + 2]];
      if (Math.hypot(x, y) < 0.1 && Number.isFinite(x)) throw new Error('el lidar se ve a sí mismo');
      if (Math.abs(x - 3.5) < 0.05 && Math.abs(y) < 0.5 && z > -1.3 && z < -0.3) caja++;
    }
    expect(caja).toBeGreaterThan(50);
    r.dispose();
  });

  it('la ZED 2 en un escenario publica su IMU interna como zed-ros2-wrapper: /zed/zed_node/imu/data en zed_imu_link a 100 Hz', async () => {
    const { SimRunner } = await import('../src/core/runner');
    const { leerCabecera } = await import('../src/sensores/contrato');
    const r = await SimRunner.create({ version: 2, nombre: 'zed', categoria: 'terrestre', mundo: { tipo: 'terrestre' }, sensores: [{ tipo: 'zed2', pos: [0, 0, 1] }] }, 1);
    const vistos = new Map<string, { frame_id: string; n: number }>();
    (r as unknown as { ros: unknown }).ros = {
      publish: (topic: string, _tipo: string, payload: Uint8Array) => {
        const v = vistos.get(topic);
        vistos.set(topic, { frame_id: topic === '/clock' ? '' : leerCabecera(payload).frame_id, n: (v?.n ?? 0) + 1 });
        return Promise.resolve(true);
      },
    };
    r.step(1500); // 3 s
    const imu = vistos.get('/zed/zed_node/imu/data');
    expect(imu?.frame_id).toBe('zed_imu_link');
    expect(imu!.n).toBeGreaterThanOrEqual(299);
    expect(imu!.n).toBeLessThanOrEqual(301);
    r.dispose();
  });

  it('un sensor nuevo de un tipo existente es solo un JSON', async () => {
    const { writeFileSync, rmSync } = await import('node:fs');
    const ficha = {
      id: 'imu_prueba_test', tipo: 'imu', fabricante: 'prueba', modelo: 'IMU de prueba', fuente: ['test'],
      parametros: { hz: 100, giro: { densidad_ruido_dps_rthz: 0.01, inestabilidad_sesgo_dph: 5 }, acel: { densidad_ruido_ug_rthz: 100, inestabilidad_sesgo_ug: 50 } },
      ros: { driver: 'prueba', topics: [{ rol: 'imu', nombre: '/prueba/imu', tipo: 'sensor_msgs/msg/Imu', frame_id: 'prueba_imu' }] },
    };
    writeFileSync('sensores/imu_prueba_test.json', JSON.stringify(ficha));
    try {
      const f = await leerSensor('imu_prueba_test');
      const spec = imuDesdeParametros(f.parametros);
      expect(spec.rate).toBe(100);
      const g = allanDeEje(spec.gyroNoise, 7);
      expect(Math.abs(g.arw / (0.01 * GRADO) - 1)).toBeLessThan(0.1);
      expect(Math.abs(g.min / ((5 * GRADO) / 3600) - 1)).toBeLessThan(0.1);
    } finally {
      rmSync('sensores/imu_prueba_test.json', { force: true });
    }
  });
});

describe('codificador', () => {
  it('AS5047P: paso de 2π/2¹⁴, error medio nulo y desviación √(e²/2 + σ² + q²/12)', async () => {
    const { Codificador } = await import('../src/core/sensors');
    const { codificadorDesdeParametros } = await import('../src/sensores/catalogo');
    const spec = codificadorDesdeParametros((await leerSensor('as5047p')).parametros);
    const c = new Codificador(spec, new Rng(3));
    const q = c.paso;
    expect(q).toBeCloseTo((2 * Math.PI) / 16384, 12);
    const rng = new Rng(4);
    const e: number[] = [];
    for (let i = 0; i < 200000; i++) {
      const v = (rng.next() * 2 - 1) * Math.PI;
      const m = c.medir(v);
      expect(Math.abs(m / q - Math.round(m / q))).toBeLessThan(1e-6); // cuantizado
      e.push(m - v);
    }
    const media = e.reduce((a, b) => a + b, 0) / e.length;
    const sd = Math.sqrt(e.reduce((a, b) => a + (b - media) ** 2, 0) / e.length);
    const esperada = Math.sqrt(spec.errorLineal ** 2 / 2 + spec.ruido ** 2 + q ** 2 / 12);
    expect(Math.abs(media)).toBeLessThan(5 * (sd / Math.sqrt(e.length)));
    expect(Math.abs(sd / esperada - 1)).toBeLessThan(0.02);
  });
});

describe('sensores de espacio del catálogo', () => {
  it('NST: el error de actitud tiene la σ de la hoja de datos (6″ cruzados, 40″ en el eje de visión)', async () => {
    const { StarTracker } = await import('../src/core/espacio/sensores');
    const { SENSORES_CAZA } = await import('../src/core/espacio/laboratorio');
    const st = new StarTracker(SENSORES_CAZA.starTracker, new Rng(11));
    const err: number[][] = [];
    for (let k = 0; k < 20000; k++) {
      const m = st.medir(k / SENSORES_CAZA.starTracker.rate, [1, 0, 0, 0], [1, 0, 0])!;
      // q medida = δq (verdad identidad): ángulos pequeños = 2·parte vectorial
      err.push([2 * m[1], 2 * m[2], 2 * m[3]]);
    }
    const sd = (i: number) => Math.sqrt(err.reduce((a, e) => a + e[i] ** 2, 0) / err.length);
    const SEG = Math.PI / 180 / 3600;
    expect(Math.abs(sd(0) / (6 * SEG) - 1)).toBeLessThan(0.03);
    expect(Math.abs(sd(1) / (6 * SEG) - 1)).toBeLessThan(0.03);
    expect(Math.abs(sd(2) / (40 * SEG) - 1)).toBeLessThan(0.03);
  });
});
