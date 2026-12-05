// Sensores con modelo de error explícito. La verdad sale de MuJoCo; el error, de aquí (y es reproducible con la semilla).
import { Sim } from './sim';
import { Rng } from './rng';
import { AxisNoise, Delay, InertialNoise, quantize } from './noise';

export interface Stamped<T> {
  /** Tiempo de simulación en el que se tomó la medida (no el de entrega). */
  stamp: number;
  value: T;
}

/** Sensor muestreado a su propia frecuencia sobre el paso fijo de la física. */
abstract class Periodic<T> {
  private next = 0;
  constructor(protected readonly rate: number) {}
  /** Llamar tras cada paso de física; devuelve una medida cuando le toca (y ya ha pasado su latencia). */
  poll(sim: Sim): Stamped<T> | null {
    if (sim.time + 1e-12 >= this.next) {
      this.next += 1 / this.rate;
      return this.sample(sim);
    }
    return null;
  }
  protected abstract sample(sim: Sim): Stamped<T> | null;
}

// ---------------------------------------------------------------- IMU
export interface ImuSpec {
  /** Nombres de los sensores MuJoCo <gyro> y <accelerometer> (en el mismo site). */
  gyro: string;
  accel: string;
  rate: number;
  gyroNoise: AxisNoise;
  accelNoise: AxisNoise;
  /**
   * Errores fijos de fabricación (hoja de datos): factor de escala 1σ por eje (fracción) y desalineación 1σ entre
   * ejes [rad]. Se sortean una vez por IMU: medida = (I + S + M)·verdad + ruido.
   */
  gyroErr?: { escala: number; desalineacion: number };
  accelErr?: { escala: number; desalineacion: number };
}
export interface ImuSample {
  gyro: Float64Array;
  accel: Float64Array;
}

/** Valores típicos de una IMU MEMS de consumo (tipo BMI088): ARW 0,014°/√s, VRW 0,0025 m/s/√s… */
export const MEMS_IMU: Pick<ImuSpec, 'gyroNoise' | 'accelNoise'> = {
  gyroNoise: { white: 2.4e-4, biasWalk: 2e-5, biasInit: 5e-3 },
  accelNoise: { white: 2.0e-3, biasWalk: 3e-4, biasInit: 2e-2 },
};

/** Matriz I + S + M con escala y desalineación sorteadas (o null si no hay). */
function matrizError(e: { escala: number; desalineacion: number } | undefined, rng: Rng): number[] | null {
  if (!e) return null;
  const m = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) m[3 * i + j] += i === j ? e.escala * rng.gauss() : e.desalineacion * rng.gauss();
  return m;
}
const aplicarMatriz = (m: number[] | null, v: Float64Array) => {
  if (!m) return;
  const [x, y, z] = v;
  for (let i = 0; i < 3; i++) v[i] = m[3 * i] * x + m[3 * i + 1] * y + m[3 * i + 2] * z;
};

export class Imu extends Periodic<ImuSample> {
  private g: InertialNoise;
  private a: InertialNoise;
  private readonly mg: number[] | null;
  private readonly ma: number[] | null;
  constructor(
    private readonly spec: ImuSpec,
    rng: Rng,
  ) {
    super(spec.rate);
    this.g = new InertialNoise(spec.gyroNoise, rng.fork(`${spec.gyro}/g`));
    this.a = new InertialNoise(spec.accelNoise, rng.fork(`${spec.accel}/a`));
    this.mg = matrizError(spec.gyroErr, rng.fork(`${spec.gyro}/gm`));
    this.ma = matrizError(spec.accelErr, rng.fork(`${spec.accel}/am`));
  }
  /** Giro que se suma a la verdad de MuJoCo (p. ej. el del marco LVLH, que gira: el giróscopo mide el inercial). */
  giroExtra: (() => ArrayLike<number>) | null = null;
  get gyroBias() {
    return this.g.bias;
  }
  /** Fallo: salto brusco en el sesgo de un eje del giróscopo [rad/s]. */
  saltoSesgo(eje: number, valor: number) {
    this.g.bias[eje] += valor;
  }
  get accelBias() {
    return this.a.bias;
  }
  protected sample(sim: Sim) {
    const gyro = sim.sensor(this.spec.gyro);
    if (this.giroExtra) {
      const e = this.giroExtra();
      for (let i = 0; i < 3; i++) gyro[i] += e[i];
    }
    const accel = sim.sensor(this.spec.accel);
    const dt = 1 / this.rate;
    aplicarMatriz(this.mg, gyro);
    aplicarMatriz(this.ma, accel);
    this.g.apply(gyro, dt);
    this.a.apply(accel, dt);
    return { stamp: sim.time, value: { gyro, accel } };
  }
}

// ---------------------------------------------------------------- GPS
export interface GpsSpec {
  /** Sensor <framepos> del receptor. */
  pos: string;
  rate: number;
  /** Desviación horizontal y vertical [m]. */
  sigmaH: number;
  sigmaV: number;
  /** Error correlado (multicamino/atmósfera): constante de tiempo [s] y desviación [m]. */
  tau: number;
  sigmaBias: number;
  latency: number;
}
export class Gps extends Periodic<[number, number, number]> {
  private bias = [0, 0, 0];
  private q: Delay<[number, number, number]>;
  constructor(
    private readonly spec: GpsSpec,
    private readonly rng: Rng,
  ) {
    super(spec.rate);
    this.q = new Delay(spec.latency);
  }
  protected sample(sim: Sim) {
    const p = sim.sensor(this.spec.pos);
    const dt = 1 / this.rate;
    // Gauss-Markov de primer orden: estacionario con desviación sigmaBias
    const a = Math.exp(-dt / this.spec.tau);
    const s = this.spec.sigmaBias * Math.sqrt(1 - a * a);
    this.bias = this.bias.map((b) => a * b + s * this.rng.gauss());
    const m: [number, number, number] = [
      p[0] + this.bias[0] + this.spec.sigmaH * this.rng.gauss(),
      p[1] + this.bias[1] + this.spec.sigmaH * this.rng.gauss(),
      p[2] + this.bias[2] + this.spec.sigmaV * this.rng.gauss(),
    ];
    this.q.push(sim.time, m);
    const out = this.q.pop(sim.time);
    return out ? { stamp: out.t, value: out.v } : null;
  }
}

// ---------------------------------------------------------------- Lidar
export interface LidarSpec {
  /** Site de montaje: los rayos salen de su origen, en su plano XY (2D) o en varias capas (3D). */
  site: string;
  /** Cuerpo propio a ignorar (para que el lidar no se vea a sí mismo). */
  body: string;
  rate: number;
  beams: number;
  fov: number; // rad
  /** Elevaciones de las capas [rad]; [0] = lidar 2D. */
  layers: number[];
  rangeMin: number;
  rangeMax: number;
  sigma: number; // ruido de distancia [m]
  /** Ruido proporcional a la distancia (fracción): σ = sigma + sigmaRel·d. */
  sigmaRel?: number;
  dropout: number; // probabilidad de no devolver eco
  resolution: number; // cuantización [m]
  /** Distancia a la que la intensidad de un blanco perfecto satura (255) [m]. */
  rangoReferencia?: number;
}
export interface LidarScan {
  angleMin: number;
  angleInc: number;
  layers: number[];
  /** ranges[capa*beams + haz]; NaN = sin eco. */
  ranges: Float32Array;
  /** Intensidad de cada haz (0–255; 0 sin eco), como los drivers: I = 255·ρ·(r_ref/r)² con un 5 % de ruido. */
  intensidades: Float32Array;
}

/**
 * Intensidad de un eco (0–255, entera): reflectividad ρ (ya multiplicada por |cos θ| de la incidencia: superficie
 * lambertiana), distancia y un 5 % de ruido multiplicativo.
 */
export function intensidadEco(rho: number, d: number, rRef: number, rng: Rng) {
  const i = 255 * rho * Math.min(1, (rRef / Math.max(d, 1e-3)) ** 2) * (1 + 0.05 * rng.gauss());
  return Math.max(0, Math.min(255, Math.round(i)));
}
export class Lidar extends Periodic<LidarScan> {
  /** Ruido de la intensidad, aparte: no cambia la secuencia de las distancias. */
  private readonly rngI: Rng;
  constructor(
    private readonly spec: LidarSpec,
    private readonly rng: Rng,
  ) {
    super(spec.rate);
    this.rngI = rng.fork('intensidad');
  }
  protected sample(sim: Sim) {
    const s = this.spec;
    const p = sim.sitePos(s.site);
    const R = sim.siteMat(s.site);
    const exclude = sim.bodies.get(s.body) ?? -1;
    const ranges = new Float32Array(s.beams * s.layers.length);
    const intensidades = new Float32Array(s.beams * s.layers.length);
    const inc = s.beams > 1 ? s.fov / (s.fov >= 2 * Math.PI - 1e-9 ? s.beams : s.beams - 1) : 0;
    const a0 = -s.fov / 2;
    // todos los haces de una capa en una sola llamada (mj_multiRay): ~10× más rápido que un mj_ray por haz
    const vecs = new Float64Array(3 * s.beams);
    s.layers.forEach((el, li) => {
      for (let i = 0; i < s.beams; i++) {
        const az = a0 + i * inc;
        const l = [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)];
        for (let r = 0; r < 3; r++) vecs[3 * i + r] = R[3 * r] * l[0] + R[3 * r + 1] * l[1] + R[3 * r + 2] * l[2];
      }
      const { dist, geom, normal } = sim.multiRayGeom(p, vecs, exclude);
      for (let i = 0; i < s.beams; i++) {
        let d = dist[i];
        if (d < 0 || d > s.rangeMax || d < s.rangeMin || this.rng.next() < s.dropout) d = NaN;
        else d = quantize(d + (s.sigma + (s.sigmaRel ?? 0) * d) * this.rng.gauss(), s.resolution);
        ranges[li * s.beams + i] = d;
        if (Number.isFinite(d)) {
          // superficie lambertiana: la intensidad cae con el coseno del ángulo de incidencia
          const cos = Math.abs(vecs[3 * i] * normal[3 * i] + vecs[3 * i + 1] * normal[3 * i + 1] + vecs[3 * i + 2] * normal[3 * i + 2]);
          intensidades[li * s.beams + i] = intensidadEco(sim.reflectividad(geom[i]) * cos, d, s.rangoReferencia ?? 2, this.rngI);
        }
      }
    });
    return { stamp: sim.time, value: { angleMin: a0, angleInc: inc, layers: s.layers, ranges, intensidades } };
  }
}

// ---------------------------------------------------------------- Lidar 3D giratorio (hito 9)
export interface Lidar3DSpec {
  site: string;
  body: string;
  /** Vueltas por segundo (Hz). */
  rate: number;
  /** Columnas por vuelta (resolución horizontal = 360° / columnas). */
  columnas: number;
  /** Elevaciones de los canales [rad] (16 de −15° a +15°, como un VLP-16). */
  canales: number[];
  rangeMin: number;
  rangeMax: number;
  sigma: number;
  dropout: number;
  resolution: number;
  /**
   * Retorno que se publica, como los modos de los lidar reales: 'fuerte' (el más intenso: el de un solo rayo),
   * 'ultimo' o 'doble' (los dos, si son distintos). 'ultimo' y 'doble' lanzan tres sub-rayos por haz dentro de su
   * divergencia: en un borde, el haz toca dos superficies y da dos ecos.
   */
  retorno?: 'fuerte' | 'ultimo' | 'doble';
  /** Divergencia horizontal del haz [rad] (VLP-16: 3 mrad). */
  divergencia?: number;
  /** Distancia a la que la intensidad de un blanco perfecto satura (255) [m]: I = 255·ρ·(r_ref/r)². */
  rangoReferencia?: number;
  /**
   * Campos de un Ouster (hito 17): reflectividad calibrada (255·ρ, sin depender de la distancia ni del ángulo: es
   * lo que calibra el fabricante; 2 % de ruido) y luz ambiente en el infrarrojo cercano (`ambiente`·ρ cuentas, con
   * ruido de Poisson: el sol o la luz de la sala que refleja la superficie).
   */
  ouster?: { ambiente: number };
}
export interface Nube {
  /** x, y, z en el marco del lidar (al empezar la vuelta), por punto. NaN si no hubo eco. */
  xyz: Float32Array;
  /** Canal de cada punto. */
  canal: Uint16Array;
  /** Intensidad de cada punto (0–255, como la de los drivers): reflectividad y distancia, con ruido. */
  intensidad: Float32Array;
  /** Solo con `ouster`: reflectividad calibrada (0–255) y luz ambiente [cuentas] de cada punto. */
  reflectividad?: Uint16Array;
  ambiente?: Uint16Array;
}

/**
 * Lidar 3D que gira: en cada paso de física barre el sector que le toca (todas las elevaciones a la vez, con
 * mj_multiRay). Así el coste se reparte entre pasos (sin picos de jitter) y, como en uno real, una vuelta tomada
 * mientras el robot se mueve sale algo deformada. Los puntos van en el marco del lidar en el instante del disparo.
 */
export class Lidar3D {
  private col = 0;
  private inicio = 0;
  private xyz: Float32Array;
  private canal: Uint16Array;
  private intensidad: Float32Array;
  private reflect: Uint16Array | undefined;
  private ambiente: Uint16Array | undefined;
  /** Puntos por haz: 2 en doble retorno (el segundo, NaN si no hay). */
  private readonly porHaz: number;
  /** Ruido de la intensidad, aparte: no cambia la secuencia de las distancias. */
  private readonly rngI: Rng;
  constructor(
    readonly spec: Lidar3DSpec,
    private readonly rng: Rng,
  ) {
    this.porHaz = spec.retorno === 'doble' ? 2 : 1;
    this.rngI = rng.fork('intensidad');
    const n = spec.columnas * spec.canales.length * this.porHaz;
    this.xyz = new Float32Array(3 * n);
    this.canal = new Uint16Array(n);
    this.intensidad = new Float32Array(n);
    if (spec.ouster) {
      this.reflect = new Uint16Array(n);
      this.ambiente = new Uint16Array(n);
    }
  }

  /** Llamar tras cada paso: barre lo que toca hasta este instante; devuelve la nube al completar una vuelta. */
  poll(sim: Sim): Stamped<Nube> | null {
    const s = this.spec;
    const hasta = Math.min(s.columnas, Math.floor((sim.time - this.inicio) * s.rate * s.columnas + 1e-9));
    if (hasta > this.col) this.barrer(sim, this.col, hasta);
    this.col = Math.max(this.col, hasta);
    if (this.col < s.columnas) return null;
    const out = { stamp: this.inicio, value: { xyz: this.xyz, canal: this.canal, intensidad: this.intensidad, reflectividad: this.reflect, ambiente: this.ambiente } };
    const n = s.columnas * s.canales.length * this.porHaz;
    this.xyz = new Float32Array(3 * n);
    this.canal = new Uint16Array(n);
    this.intensidad = new Float32Array(n);
    if (s.ouster) {
      this.reflect = new Uint16Array(n);
      this.ambiente = new Uint16Array(n);
    }
    this.col = 0;
    this.inicio += 1 / s.rate;
    return out;
  }

  private barrer(sim: Sim, c0: number, c1: number) {
    const s = this.spec;
    const p = sim.sitePos(s.site);
    const R = sim.siteMat(s.site);
    const exclude = sim.bodies.get(s.body) ?? -1;
    const nc = s.canales.length;
    const nr = (c1 - c0) * nc;
    // sub-rayos por haz: el centro y, con 'ultimo' o 'doble', los dos bordes de la divergencia (energía ½, ¼, ¼)
    const sub = s.retorno === 'ultimo' || s.retorno === 'doble' ? [0, -0.5, 0.5] : [0];
    const energia = sub.length === 3 ? [0.5, 0.25, 0.25] : [1];
    const div = s.divergencia ?? 0.003;
    const vecs = new Float64Array(3 * nr * sub.length);
    const loc = new Float64Array(3 * nr);
    let k = 0;
    for (let c = c0; c < c1; c++) {
      const az = -Math.PI + (2 * Math.PI * c) / s.columnas;
      for (const el of s.canales) {
        loc.set([Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)], 3 * k);
        sub.forEach((f, j) => {
          const a = az + f * div;
          const l = [Math.cos(el) * Math.cos(a), Math.cos(el) * Math.sin(a), Math.sin(el)];
          const o = 3 * (k * sub.length + j);
          for (let r = 0; r < 3; r++) vecs[o + r] = R[3 * r] * l[0] + R[3 * r + 1] * l[1] + R[3 * r + 2] * l[2];
        });
        k++;
      }
    }
    const { dist, geom, normal } = sim.multiRayGeom(p, vecs, exclude, s.rangeMax);
    for (let i = 0; i < nr; i++) {
      // ecos del haz: los sub-rayos a menos de 0,3 m entre sí forman uno (distancia media ponderada por energía)
      const ecos: { d: number; i: number; rho: number; e: number }[] = [];
      for (let j = 0; j < sub.length; j++) {
        const d = dist[i * sub.length + j];
        if (d < 0 || d > s.rangeMax || d < s.rangeMin) continue;
        const e = energia[j];
        // lambertiana: |cos θ| entre el rayo y la normal de la superficie
        const o = 3 * (i * sub.length + j);
        const cos = Math.abs(vecs[o] * normal[o] + vecs[o + 1] * normal[o + 1] + vecs[o + 2] * normal[o + 2]);
        const rho = sim.reflectividad(geom[i * sub.length + j]);
        const inten = e * rho * cos * Math.min(1, ((s.rangoReferencia ?? 5) / d) ** 2);
        const g = ecos.find((x) => Math.abs(x.d - d) < 0.3);
        if (g) {
          g.d = (g.d * g.i + d * inten) / (g.i + inten || 1);
          g.i += inten;
          g.rho = (g.rho * g.e + rho * e) / (g.e + e);
          g.e += e;
        } else ecos.push({ d, i: inten, rho, e });
      }
      type Eco = (typeof ecos)[number];
      const fuerte = ecos.reduce<Eco | null>((a, b) => (!a || b.i > a.i ? b : a), null);
      const ultimo = ecos.reduce<Eco | null>((a, b) => (!a || b.d > a.d ? b : a), null);
      const elegidos = s.retorno === 'ultimo' ? [ultimo] : s.retorno === 'doble' ? [fuerte, ultimo !== fuerte ? ultimo : null] : [fuerte];
      elegidos.forEach((eco, r) => {
        const idx = (c0 * nc + i) * this.porHaz + r;
        let d = eco ? eco.d : NaN;
        if (eco && this.rng.next() < s.dropout) d = NaN;
        else if (eco) d = quantize(d + s.sigma * this.rng.gauss(), s.resolution);
        this.xyz[3 * idx] = d * loc[3 * i];
        this.xyz[3 * idx + 1] = d * loc[3 * i + 1];
        this.xyz[3 * idx + 2] = d * loc[3 * i + 2];
        this.canal[idx] = i % nc;
        // intensidad: la del eco (ya con su energía y su distancia), en 0–255 con ruido
        this.intensidad[idx] = eco && Number.isFinite(d) ? intensidadEco(eco.i / Math.min(1, ((s.rangoReferencia ?? 5) / eco.d) ** 2), eco.d, s.rangoReferencia ?? 5, this.rngI) : 0;
        if (s.ouster && this.reflect && this.ambiente && eco && Number.isFinite(d)) {
          this.reflect[idx] = Math.max(0, Math.min(255, Math.round(255 * eco.rho * (1 + 0.02 * this.rngI.gauss()))));
          const amb = s.ouster.ambiente * eco.rho;
          this.ambiente[idx] = Math.max(0, Math.min(65535, Math.round(amb + Math.sqrt(amb) * this.rngI.gauss())));
        }
      });
    }
  }
}

// ---------------------------------------------------------------- Cámara (de marcadores)
export interface CameraSpec {
  /** Site de la cámara. Convención óptica: z hacia delante, x a la derecha, y hacia abajo. */
  site: string;
  rate: number;
  width: number;
  height: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  /** Distorsión de Brown-Conrady: k1, k2, p1, p2, k3. */
  dist: [number, number, number, number, number];
  /** Ruido de detección de cada marcador [px]. */
  sigmaPx: number;
  /** Tiempo de lectura de una fila (rolling shutter) [s]; 0 = obturador global. */
  lineTime: number;
  /** Retardo desde la captura hasta que la imagen está disponible [s]. */
  latency: number;
  /** Sites de los marcadores que se detectan. */
  markers: string[];
}
export interface MarkerDetection {
  name: string;
  u: number;
  v: number;
}

/** Proyección pinhole + distorsión de Brown-Conrady de un punto en el marco óptico. */
export function project(c: Pick<CameraSpec, 'fx' | 'fy' | 'cx' | 'cy' | 'dist'>, pc: number[]): [number, number] | null {
  if (pc[2] <= 1e-6) return null;
  const x = pc[0] / pc[2];
  const y = pc[1] / pc[2];
  const [k1, k2, p1, p2, k3] = c.dist;
  const r2 = x * x + y * y;
  const radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
  const xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
  const yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
  return [c.fx * xd + c.cx, c.fy * yd + c.cy];
}

export class MarkerCamera extends Periodic<MarkerDetection[]> {
  private q: Delay<MarkerDetection[]>;
  private prev: { t: number; cam: number[]; R: Float64Array; pts: number[][] } | null = null;
  constructor(
    private readonly spec: CameraSpec,
    private readonly rng: Rng,
  ) {
    super(spec.rate);
    this.q = new Delay(spec.latency);
  }
  /** Marco óptico ← mundo. El site tiene x adelante, y izquierda, z arriba (convención ROS de cuerpo). */
  private toOptical(R: Float64Array, cam: number[], p: number[]) {
    const d = [p[0] - cam[0], p[1] - cam[1], p[2] - cam[2]];
    const b = [0, 1, 2].map((c) => R[c] * d[0] + R[3 + c] * d[1] + R[6 + c] * d[2]); // Rᵀ·d
    return [-b[1], -b[2], b[0]];
  }
  protected sample(sim: Sim) {
    const s = this.spec;
    const cam = sim.sitePos(s.site);
    const R = sim.siteMat(s.site);
    const pts = s.markers.map((m) => sim.sitePos(m));
    const t = sim.time;
    // velocidades por diferencias con la captura anterior (para el rolling shutter)
    const prev = this.prev;
    const dt = prev ? t - prev.t : 0;
    const det: MarkerDetection[] = [];
    s.markers.forEach((name, i) => {
      let uv = project(s, this.toOptical(R, cam, pts[i]));
      if (uv && s.lineTime > 0 && prev && dt > 0) {
        // la fila v se expone δ = v·lineTime después del comienzo: extrapola cámara y punto a ese instante
        for (let it = 0; it < 2 && uv; it++) {
          const delta = uv[1] * s.lineTime;
          const k = delta / dt;
          const camD = cam.map((c, j) => c + (c - prev.cam[j]) * k);
          const ptD = pts[i].map((c, j) => c + (c - prev.pts[i][j]) * k);
          const RD = R.map((r, j) => r + (r - prev.R[j]) * k) as Float64Array;
          uv = project(s, this.toOptical(RD, camD, ptD));
        }
      }
      if (!uv) return;
      const u = uv[0] + s.sigmaPx * this.rng.gauss();
      const v = uv[1] + s.sigmaPx * this.rng.gauss();
      if (u >= 0 && u < s.width && v >= 0 && v < s.height) det.push({ name, u, v });
    });
    this.prev = { t, cam, R, pts };
    this.q.push(t, det);
    const out = this.q.pop(t);
    return out ? { stamp: out.t, value: out.v } : null;
  }
}

// ---------------------------------------------------------------- Odometría de ruedas
export interface OdomSpec {
  /** Sensores <jointvel> de las ruedas izquierda y derecha. */
  left: string;
  right: string;
  radius: number;
  track: number; // separación entre ruedas [m]
  rate: number;
  /** Error de escala de cada rueda (radio mal calibrado) y deslizamiento aleatorio relativo. */
  scaleL: number;
  scaleR: number;
  slipSigma: number;
}
export class WheelOdometry extends Periodic<{ x: number; y: number; th: number; v: number; w: number }> {
  private x = 0;
  private y = 0;
  private th = 0;
  constructor(
    private readonly spec: OdomSpec,
    private readonly rng: Rng,
  ) {
    super(spec.rate);
  }
  protected sample(sim: Sim) {
    const s = this.spec;
    const dt = 1 / this.rate;
    const wl = sim.sensor(s.left)[0] * s.radius * s.scaleL * (1 + s.slipSigma * this.rng.gauss());
    const wr = sim.sensor(s.right)[0] * s.radius * s.scaleR * (1 + s.slipSigma * this.rng.gauss());
    const v = (wl + wr) / 2;
    const w = (wr - wl) / s.track;
    this.x += v * Math.cos(this.th + (w * dt) / 2) * dt;
    this.y += v * Math.sin(this.th + (w * dt) / 2) * dt;
    this.th += w * dt;
    return { stamp: sim.time, value: { x: this.x, y: this.y, th: this.th, v, w } };
  }
}

// ---------------------------------------------------------------- Fuerza / par y tacto
export interface ForceTorqueSpec {
  /** Sensores MuJoCo <force> y <torque> en el mismo site. */
  force: string;
  torque: string;
  rate: number;
  forceNoise: AxisNoise;
  torqueNoise: AxisNoise;
  /** Saturación (rango de medida) [N] y [N·m]. */
  forceRange: number;
  torqueRange: number;
}
/** Valores típicos de un sensor F/T de muñeca pequeño (galgas): ~0,05 N de ruido a 500 Hz y deriva lenta del cero. */
export const WRIST_FT: Omit<ForceTorqueSpec, 'force' | 'torque'> = {
  rate: 500,
  forceNoise: { white: 2e-3, biasWalk: 2e-3, biasInit: 0.05 },
  torqueNoise: { white: 1e-4, biasWalk: 1e-4, biasInit: 2e-3 },
  forceRange: 50,
  torqueRange: 2,
};
export interface WrenchSample {
  force: Float64Array;
  torque: Float64Array;
}
export class ForceTorque extends Periodic<WrenchSample> {
  private f: InertialNoise;
  private t: InertialNoise;
  constructor(
    private readonly spec: ForceTorqueSpec,
    rng: Rng,
  ) {
    super(spec.rate);
    this.f = new InertialNoise(spec.forceNoise, rng.fork(`${spec.force}/f`));
    this.t = new InertialNoise(spec.torqueNoise, rng.fork(`${spec.torque}/t`));
  }
  protected sample(sim: Sim) {
    const force = sim.sensor(this.spec.force);
    const torque = sim.sensor(this.spec.torque);
    const dt = 1 / this.rate;
    this.f.apply(force, dt);
    this.t.apply(torque, dt);
    const sat = (v: Float64Array, r: number) => v.forEach((x, i) => (v[i] = Math.max(-r, Math.min(r, x))));
    sat(force, this.spec.forceRange);
    sat(torque, this.spec.torqueRange);
    return { stamp: sim.time, value: { force, torque } };
  }
}

/** Sensor táctil (suma de fuerzas normales en la almohadilla): ruido proporcional, umbral de detección y cuantización. */
export interface TouchSpec {
  sensor: string;
  rate: number;
  /** Ruido relativo (fracción de la lectura) y ruido de fondo [N]. */
  relNoise: number;
  floorNoise: number;
  /** Por debajo de este valor la almohadilla no detecta nada [N]. */
  threshold: number;
  resolution: number;
}
export class Touch extends Periodic<number> {
  constructor(
    private readonly spec: TouchSpec,
    private readonly rng: Rng,
  ) {
    super(spec.rate);
  }
  protected sample(sim: Sim) {
    const s = this.spec;
    const verdad = sim.sensor(s.sensor)[0];
    let v = verdad * (1 + s.relNoise * this.rng.gauss()) + s.floorNoise * this.rng.gauss();
    v = v < s.threshold ? 0 : quantize(v, s.resolution);
    return { stamp: sim.time, value: v };
  }
}

// ---------------------------------------------------------------- Codificador angular (hito 15)
/**
 * Codificador absoluto: error de linealidad (INL) como un armónico de primer orden fijo, ruido blanco y cuantización
 * a 2^bits pasos por vuelta.  medida = q + e·sin(q + φ) + N(0, σ),  cuantizada a 2π/2^bits
 */
export interface CodificadorSpec {
  bits: number;
  /** Amplitud del error de linealidad [rad] y ruido 1σ [rad]. */
  errorLineal: number;
  ruido: number;
}
export class Codificador {
  private readonly fase: number;
  constructor(
    readonly spec: CodificadorSpec,
    private readonly rng: Rng,
  ) {
    this.fase = 2 * Math.PI * rng.next();
  }
  get paso() {
    return (2 * Math.PI) / 2 ** this.spec.bits;
  }
  medir(q: number): number {
    const s = this.spec;
    return quantize(q + s.errorLineal * Math.sin(q + this.fase) + s.ruido * this.rng.gauss(), this.paso);
  }
}
