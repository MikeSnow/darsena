// Hito 9: lidar 3D giratorio, PointCloud2 y modelo de error de la cámara de profundidad.
import { describe, expect, it } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { Rng } from '../src/core/rng';
import { D435, RuidoProfundidad, ruidoProfundidad, sigmaProfundidad } from '../src/core/profundidad';
import { CdrReader } from '../src/ros/cdr';
import { encodePointCloud2 } from '../src/ros/msgs';

describe('cámara de profundidad', () => {
  it('ruido σ = a + b·z² (±5 %), sin sesgo, 1 % de huecos y nada fuera de rango', () => {
    const rng = new Rng(3);
    for (const z of [0.5, 2, 4]) {
      const d = new Float32Array(200000).fill(z);
      ruidoProfundidad(d, rng);
      const ok = Array.from(d).filter(Number.isFinite);
      const m = ok.reduce((a, b) => a + b, 0) / ok.length;
      const s = Math.sqrt(ok.reduce((a, b) => a + (b - m) ** 2, 0) / (ok.length - 1));
      // la cuantización de 1 mm suma 1 mm²/12 a la varianza
      const esperada = Math.sqrt(sigmaProfundidad(D435, z) ** 2 + D435.resolucion ** 2 / 12);
      expect(Math.abs(s / esperada - 1)).toBeLessThan(0.05);
      expect(Math.abs(m - z)).toBeLessThan(5 * (esperada / Math.sqrt(ok.length)) + 1e-4);
      expect(Math.abs(1 - ok.length / d.length - D435.huecos)).toBeLessThan(0.002);
    }
    const fuera = new Float32Array([0.05, 7, 0, Infinity]);
    ruidoProfundidad(fuera, rng);
    expect(Array.from(fuera).every((x) => Number.isNaN(x))).toBe(true);
  });
});

describe('cámara de profundidad (versión rápida con tablas)', () => {
  it('mismas estadísticas que la directa, y reproducible con la semilla', () => {
    const tablas = new RuidoProfundidad(new Rng(9));
    for (const z of [0.5, 2, 4]) {
      // 300 fotogramas pequeños: cada uno empieza en otro punto de las tablas
      const ok: number[] = [];
      let total = 0;
      for (let f = 0; f < 300; f++) {
        const d = new Float32Array(1000).fill(z);
        tablas.aplicar(d, new Rng(f).fork('foto'));
        total += d.length;
        for (const x of d) if (Number.isFinite(x)) ok.push(x);
      }
      const m = ok.reduce((a, b) => a + b, 0) / ok.length;
      const s = Math.sqrt(ok.reduce((a, b) => a + (b - m) ** 2, 0) / (ok.length - 1));
      const esperada = Math.sqrt(sigmaProfundidad(D435, z) ** 2 + D435.resolucion ** 2 / 12);
      expect(Math.abs(s / esperada - 1)).toBeLessThan(0.05);
      expect(Math.abs(1 - ok.length / total - D435.huecos)).toBeLessThan(0.002);
    }
    const a = new Float32Array(500).fill(2);
    const b = new Float32Array(500).fill(2);
    new RuidoProfundidad(new Rng(4)).aplicar(a, new Rng(1));
    new RuidoProfundidad(new Rng(4)).aplicar(b, new Rng(1));
    expect(Array.from(a)).toEqual(Array.from(b));
  });
});

describe('lidar 3D', () => {
  it('una vuelta cada 0,1 s con los 16 canales × 1800 columnas de la VLP-16; ve las paredes y el suelo donde están', async () => {
    const r = await SimRunner.create('diferencial_3d', 1);
    let nube: { stamp: number; xyz: Float32Array } | null = null;
    for (let k = 0; k < 60 && !nube; k++) {
      r.step(1);
      if (r.ultimaNube) nube = r.ultimaNube;
    }
    expect(nube).not.toBeNull();
    expect(nube!.stamp).toBe(0);
    expect(nube!.xyz.length).toBe(3 * 16 * r.lidar3d!.spec.columnas);
    const pts: number[][] = [];
    for (let i = 0; i < nube!.xyz.length / 3; i++) if (Number.isFinite(nube!.xyz[3 * i])) pts.push([nube!.xyz[3 * i], nube!.xyz[3 * i + 1], nube!.xyz[3 * i + 2]]);
    // las paredes miden 0,5 m y el lidar está a 0,2 m: los canales que suben pasan por encima a unos metros
    expect(pts.length / (16 * r.lidar3d!.spec.columnas)).toBeGreaterThan(0.6);
    // pared este (cara interior en x = 3,0): los puntos casi horizontales hacia +x
    const lidar = r.sim.sitePos('lidar3d');
    // (más allá de 2,5 m: el canal de −5° ya toca el suelo a 0,2/tan 5° = 2,3 m)
    const este = pts.filter((p) => Math.abs(p[1]) < 0.05 && Math.abs(p[2]) < 0.2 && p[0] > 2.5);
    expect(este.length).toBeGreaterThan(0);
    for (const p of este) expect(Math.abs(p[0] + lidar[0] - 3.0)).toBeLessThan(0.06);
    // suelo: los puntos del canal más bajo (−15°) que no chocan antes con algo están a −altura del lidar
    const suelo = pts.filter((p) => p[2] < -0.1 && Math.hypot(p[0], p[1]) < 1);
    expect(suelo.length).toBeGreaterThan(50);
    const zs = suelo.map((p) => p[2]).sort((a, b) => a - b);
    expect(Math.abs(zs[zs.length >> 1] + lidar[2])).toBeLessThan(0.01);
    r.dispose();
  });

  it('PointCloud2: cabecera, campos y puntos (sin los que no tienen eco)', () => {
    const xyz = new Float32Array([1, 2, 3, NaN, NaN, NaN, 4, 5, 6]);
    const canal = new Uint16Array([0, 1, 15]);
    const intensidad = new Float32Array([200, 0, 37]);
    const c = new CdrReader(encodePointCloud2({ stamp: { sec: 1, nanosec: 5 }, frame: 'lidar3d', xyz, canal, intensidad }));
    expect([c.i32(), c.u32(), c.str()]).toEqual([1, 5, 'lidar3d']);
    expect([c.u32(), c.u32()]).toEqual([1, 2]); // height, width: 2 puntos válidos
    const nc = c.u32();
    const campos = Array.from({ length: nc }, () => [c.str(), c.u32(), c.u8(), c.u32()]);
    // los del driver de Velodyne: x, y, z, intensity (float32) y ring (uint16)
    expect(campos.map((f) => f[0])).toEqual(['x', 'y', 'z', 'intensity', 'ring']);
    expect(campos.map((f) => f[1])).toEqual([0, 4, 8, 12, 16]);
    c.u8();
    expect([c.u32(), c.u32()]).toEqual([20, 40]); // point_step, row_step
    const largo = c.u32();
    const datos = new DataView(Uint8Array.from({ length: largo }, () => c.u8()).buffer);
    expect([datos.getFloat32(12, true), datos.getUint16(16, true), datos.getFloat32(20 + 12, true), datos.getUint16(20 + 16, true)]).toEqual([200, 0, 37, 15]);
  });

  it('el coste por paso sigue permitiendo más de 500 Hz de física', async () => {
    const r = await SimRunner.create('diferencial_3d', 1);
    r.step(100);
    const t0 = performance.now();
    r.step(2000);
    const hz = 2000 / ((performance.now() - t0) / 1000);
    console.log(`diferencial_3d: ${hz.toFixed(0)} Hz de física`);
    expect(hz).toBeGreaterThan(500);
    r.dispose();
  });
});
