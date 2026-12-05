// Catálogo de sensores por hoja de datos (hito 15). Cada sensor es un JSON en sensores/<id>.json con los
// parámetros en las unidades de su hoja de datos y el contrato ROS de su driver oficial (topics, tipos, frame_id,
// codificaciones). Aquí se pasan a los modelos de error genéricos de src/core: un sensor nuevo de un tipo que ya
// existe es solo un JSON.
import type { Estereo } from '../core/profundidad';
import { sesgoParaInestabilidad } from '../core/noise';
import type { AxisNoise } from '../core/noise';
import type { CodificadorSpec, ForceTorqueSpec, GpsSpec, ImuSpec, Lidar3DSpec, LidarSpec } from '../core/sensors';
import type { ModeloProfundidad } from '../core/profundidad';
import type { MagnetometroSpec, SensorSolarSpec, StarTrackerSpec } from '../core/espacio/sensores';
import { lector, type Lector } from '../modelos/biblioteca';

export type TipoSensor = 'imu' | 'lidar3d' | 'lidar2d' | 'rgbd' | 'gnss' | 'fuerza' | 'star_tracker' | 'sensor_solar' | 'magnetometro' | 'codificador';

/** Un topic del contrato ROS del driver real. `rol` dice qué salida del sensor va en él. */
export interface TopicRos {
  rol: string;
  nombre: string;
  /** Tipo ROS 2 («sensor_msgs/msg/Imu»). */
  tipo: string;
  frame_id?: string;
  encoding?: string;
  hz?: number;
  qos?: 'sensor_data' | 'reliable';
}

export interface FichaSensor {
  id: string;
  tipo: TipoSensor;
  fabricante: string;
  modelo: string;
  /** De dónde salen los parámetros (hoja de datos, README del driver…). */
  fuente: string[];
  /** Parámetros que no vienen en la hoja de datos y son estimaciones. */
  estimados?: string[];
  /** Lo que el sensor real hace y Dársena todavía no. */
  no_modelado?: string[];
  notas?: string;
  parametros: Record<string, unknown>;
  ros: { driver: string; contrato?: string; topics: TopicRos[]; marcos?: string[] };
}

export async function leerSensor(id: string, l: Lector = lector()): Promise<FichaSensor> {
  return JSON.parse(new TextDecoder().decode(await l(`sensores/${id}.json`))) as FichaSensor;
}

/** «sensor_msgs/msg/Imu» → «sensor_msgs::msg::dds_::Imu_» (nombre DDS que usa rmw_zenoh). */
export const tipoDds = (t: string) => {
  const [paq, , msg] = t.split('/');
  return `${paq}::msg::dds_::${msg}_`;
};
export const topicDe = (f: FichaSensor, rol: string) => f.ros.topics.find((t) => t.rol === rol);

const GRADO = Math.PI / 180;
const G = 9.80665;
const num = (o: Record<string, unknown>, k: string, def?: number): number => {
  const v = o[k];
  if (typeof v === 'number') return v;
  if (def !== undefined) return def;
  throw new Error(`falta el parámetro «${k}»`);
};

// ---------------------------------------------------------------- IMU
/**
 * IMU desde la hoja de datos. Giróscopo: densidad de ruido [°/s/√Hz] (= ARW), inestabilidad del sesgo [°/h] (el
 * mínimo de la curva de Allan, como la dan las hojas de MEMS), sesgo de encendido [°/s], escala [%] y
 * desalineación [°]. Acelerómetro: lo mismo en µg/√Hz, µg y mg. La inestabilidad se modela como parpadeo (suma de
 * Gauss-Markov, ver `sesgoParaInestabilidad`) calibrado para que el mínimo de Allan sea el de la hoja.
 */
export function imuDesdeParametros(p: Record<string, unknown>): Omit<ImuSpec, 'gyro' | 'accel'> {
  const g = p.giro as Record<string, number>;
  const a = p.acel as Record<string, number>;
  const eje = (N: number, B: number, b0: number): AxisNoise => {
    const s = sesgoParaInestabilidad(N, B);
    return { white: N, biasWalk: s.K, biasInit: b0, gm: s.gm };
  };
  return {
    rate: num(p, 'hz'),
    gyroNoise: eje(num(g, 'densidad_ruido_dps_rthz') * GRADO, (num(g, 'inestabilidad_sesgo_dph') * GRADO) / 3600, num(g, 'sesgo_inicial_dps', 0) * GRADO),
    accelNoise: eje(num(a, 'densidad_ruido_ug_rthz') * 1e-6 * G, num(a, 'inestabilidad_sesgo_ug') * 1e-6 * G, num(a, 'sesgo_inicial_mg', 0) * 1e-3 * G),
    gyroErr: { escala: num(g, 'escala_pct', 0) / 100, desalineacion: num(g, 'desalineacion_grados', 0) * GRADO },
    accelErr: { escala: num(a, 'escala_pct', 0) / 100, desalineacion: num(a, 'desalineacion_grados', 0) * GRADO },
  };
}

// ---------------------------------------------------------------- lidar
const canales = (p: Record<string, unknown>) => {
  const n = num(p, 'canales');
  const [lo, hi] = [num(p, 'elevacion_min_grados'), num(p, 'elevacion_max_grados')];
  return Array.from({ length: n }, (_, i) => (lo + (n > 1 ? (i * (hi - lo)) / (n - 1) : 0)) * GRADO);
};
export function lidar3dDesdeParametros(p: Record<string, unknown>): Omit<Lidar3DSpec, 'site' | 'body'> {
  return {
    rate: num(p, 'hz'),
    columnas: num(p, 'columnas'),
    canales: canales(p),
    rangeMin: num(p, 'alcance_min_m'),
    rangeMax: num(p, 'alcance_max_m'),
    sigma: num(p, 'precision_m'),
    dropout: num(p, 'huecos', 0),
    resolution: num(p, 'resolucion_m', 0),
    retorno: (p.retorno as 'fuerte' | 'ultimo' | 'doble' | undefined) ?? 'fuerte',
    divergencia: num(p, 'divergencia_mrad', 3) / 1000,
    rangoReferencia: num(p, 'rango_referencia_m', 5),
    ouster: p.luz_ambiente_cuentas ? { ambiente: num(p, 'luz_ambiente_cuentas') } : undefined,
  };
}
export function lidar2dDesdeParametros(p: Record<string, unknown>): Omit<LidarSpec, 'site' | 'body'> {
  return {
    rate: num(p, 'hz'),
    beams: num(p, 'muestras_por_vuelta'),
    fov: 2 * Math.PI,
    layers: [0],
    rangeMin: num(p, 'alcance_min_m'),
    rangeMax: num(p, 'alcance_max_m'),
    sigma: num(p, 'precision_m', 0),
    sigmaRel: num(p, 'precision_relativa', 0),
    dropout: num(p, 'huecos', 0),
    resolution: num(p, 'resolucion_m', 0),
  };
}

// ---------------------------------------------------------------- RGB-D
export interface Intrinsecos {
  width: number;
  height: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
}
export const intrinsecos = (ancho: number, alto: number, hfov: number, vfov: number): Intrinsecos => ({
  width: ancho,
  height: alto,
  fx: ancho / 2 / Math.tan((hfov * GRADO) / 2),
  fy: alto / 2 / Math.tan((vfov * GRADO) / 2),
  cx: ancho / 2,
  cy: alto / 2,
});
/**
 * Cámara RGB-D: intrínsecos del color (la profundidad se registra al color, como con align_depth) y modelo de
 * error de la profundidad σ = a + b·z², con b de la hoja de datos («RMS < 2 % a 2 m» → b = 0,02/2).
 */
export function rgbdDesdeParametros(p: Record<string, unknown>): { hz: number; intr: Intrinsecos; prof: ModeloProfundidad; estereo: Estereo | null } {
  const d = p.profundidad as Record<string, number>;
  const b = d.rms_2pct_a_m ? 0.02 / d.rms_2pct_a_m : d.rms_1pct_a_m ? 0.01 / d.rms_1pct_a_m : num(d, 'b');
  return {
    hz: num(p, 'hz'),
    intr: intrinsecos(num(p, 'ancho'), num(p, 'alto'), num(p, 'hfov_grados'), num(p, 'vfov_grados')),
    prof: { a: num(d, 'a_m', 0), b, zMin: num(d, 'z_min_m'), zMax: num(d, 'z_max_m'), huecos: num(d, 'huecos', 0), resolucion: num(d, 'resolucion_m', 0.001) },
    // estéreo activo (hito 17): con línea base en la ficha
    estereo: d.linea_base_m
      ? { lineaBase: num(d, 'linea_base_m'), proyector: (d as unknown as Record<string, unknown>).proyector !== false, alcanceProyector: num(d, 'alcance_proyector_m', 4), umbralTextura: num(d, 'umbral_textura', 0.04) }
      : null,
  };
}

// ---------------------------------------------------------------- GNSS
/**
 * GNSS desde su CEP horizontal (radio que contiene el 50 % de las posiciones): σ por eje = CEP/1,1774. Una
 * fracción de la varianza es error correlado (Gauss-Markov de `tau_s`: multicamino, atmósfera) y el resto blanco.
 */
export function gnssDesdeParametros(p: Record<string, unknown>): Omit<GpsSpec, 'pos'> {
  const s = num(p, 'cep_h_m') / 1.1774;
  const f = num(p, 'fraccion_correlada', 0.5);
  const vf = num(p, 'vertical_factor', 2);
  return {
    rate: num(p, 'hz'),
    sigmaH: s * Math.sqrt(1 - f),
    sigmaV: s * vf * Math.sqrt(1 - f),
    sigmaBias: s * Math.sqrt(f),
    tau: num(p, 'tau_s', 60),
    latency: num(p, 'latencia_s', 0),
  };
}

// ---------------------------------------------------------------- fuerza/par
/** Sensor de fuerza/par: ruido 1σ del orden de su resolución, deriva lenta del cero y saturación en su rango. */
export function fuerzaDesdeParametros(p: Record<string, unknown>): Omit<ForceTorqueSpec, 'force' | 'torque'> {
  const hz = num(p, 'hz');
  const rf = num(p, 'resolucion_f_n');
  const rt = num(p, 'resolucion_t_nm');
  return {
    rate: hz,
    // ruido blanco de 1 resolución por muestra (densidad = σ/√hz… σ·√dt)
    forceNoise: { white: rf / Math.sqrt(hz), biasWalk: num(p, 'deriva_f_n_rths', 0), biasInit: 0 },
    torqueNoise: { white: rt / Math.sqrt(hz), biasWalk: num(p, 'deriva_t_nm_rths', 0), biasInit: 0 },
    forceRange: Math.max(num(p, 'rango_fxy_n'), num(p, 'rango_fz_n', 0)),
    torqueRange: num(p, 'rango_t_nm'),
  };
}

// ---------------------------------------------------------------- espacio
const SEG_ARCO = GRADO / 3600;
export const starTrackerDesdeParametros = (p: Record<string, unknown>): StarTrackerSpec => ({
  rate: num(p, 'hz'),
  sigmaCruzado: num(p, 'sigma_cruzado_arcsec') * SEG_ARCO,
  sigmaVision: num(p, 'sigma_vision_arcsec') * SEG_ARCO,
  exclusionSol: num(p, 'exclusion_sol_grados') * GRADO,
});
export const sensorSolarDesdeParametros = (p: Record<string, unknown>): SensorSolarSpec => ({
  rate: num(p, 'hz'),
  sigma: num(p, 'sigma_grados') * GRADO,
  campo: num(p, 'semicampo_grados') * GRADO,
  umbral: num(p, 'umbral_iluminacion', 0.5),
});
export const magnetometroDesdeParametros = (p: Record<string, unknown>): MagnetometroSpec => ({
  rate: num(p, 'hz'),
  sigma: num(p, 'ruido_nt') * 1e-9,
  sesgo: num(p, 'sesgo_nt', 0) * 1e-9,
});
export const codificadorDesdeParametros = (p: Record<string, unknown>): CodificadorSpec => ({
  bits: num(p, 'bits'),
  errorLineal: num(p, 'error_lineal_grados', 0) * GRADO,
  ruido: num(p, 'ruido_grados', 0) * GRADO,
});

/** Todos los parámetros convertidos según el tipo (comprueba que la ficha está completa). */
export function convertir(f: FichaSensor): unknown {
  const p = f.parametros;
  switch (f.tipo) {
    case 'imu':
      return imuDesdeParametros(p);
    case 'lidar3d':
      return { lidar: lidar3dDesdeParametros(p), imu: p.imu ? imuDesdeParametros(p.imu as Record<string, unknown>) : null };
    case 'lidar2d':
      return lidar2dDesdeParametros(p);
    case 'rgbd':
      return rgbdDesdeParametros(p);
    case 'gnss':
      return gnssDesdeParametros(p);
    case 'fuerza':
      return fuerzaDesdeParametros(p);
    case 'star_tracker':
      return starTrackerDesdeParametros(p);
    case 'sensor_solar':
      return sensorSolarDesdeParametros(p);
    case 'magnetometro':
      return magnetometroDesdeParametros(p);
    case 'codificador':
      return codificadorDesdeParametros(p);
  }
}
