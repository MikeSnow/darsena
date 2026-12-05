// Mensajes ROS 2 que publica y recibe Dársena, con su nombre de tipo DDS (el que usa rmw_zenoh en las claves).
import { CdrReader, CdrWriter } from './cdr';

export interface Time {
  sec: number;
  nanosec: number;
}
export const toTime = (t: number): Time => {
  const sec = Math.floor(t);
  return { sec, nanosec: Math.min(999_999_999, Math.round((t - sec) * 1e9)) };
};

export const TYPES = {
  Clock: 'rosgraph_msgs::msg::dds_::Clock_',
  Imu: 'sensor_msgs::msg::dds_::Imu_',
  LaserScan: 'sensor_msgs::msg::dds_::LaserScan_',
  TFMessage: 'tf2_msgs::msg::dds_::TFMessage_',
  Odometry: 'nav_msgs::msg::dds_::Odometry_',
  Twist: 'geometry_msgs::msg::dds_::Twist_',
  TwistStamped: 'geometry_msgs::msg::dds_::TwistStamped_',
  PointStamped: 'geometry_msgs::msg::dds_::PointStamped_',
  Image: 'sensor_msgs::msg::dds_::Image_',
  CameraInfo: 'sensor_msgs::msg::dds_::CameraInfo_',
  NavSatFix: 'sensor_msgs::msg::dds_::NavSatFix_',
  JointState: 'sensor_msgs::msg::dds_::JointState_',
  PoseStamped: 'geometry_msgs::msg::dds_::PoseStamped_',
  WrenchStamped: 'geometry_msgs::msg::dds_::WrenchStamped_',
  Range: 'sensor_msgs::msg::dds_::Range_',
  Bool: 'std_msgs::msg::dds_::Bool_',
  UInt16: 'std_msgs::msg::dds_::UInt16_',
  Float32: 'std_msgs::msg::dds_::Float32_',
  JointTrajectory: 'trajectory_msgs::msg::dds_::JointTrajectory_',
  QuaternionStamped: 'geometry_msgs::msg::dds_::QuaternionStamped_',
  Vector3Stamped: 'geometry_msgs::msg::dds_::Vector3Stamped_',
  Vector3: 'geometry_msgs::msg::dds_::Vector3_',
  MagneticField: 'sensor_msgs::msg::dds_::MagneticField_',
  FluidPressure: 'sensor_msgs::msg::dds_::FluidPressure_',
  Temperature: 'sensor_msgs::msg::dds_::Temperature_',
  String: 'std_msgs::msg::dds_::String_',
  PointCloud2: 'sensor_msgs::msg::dds_::PointCloud2_',
} as const;
export type TypeName = (typeof TYPES)[keyof typeof TYPES];

const header = (w: CdrWriter, t: Time, frame: string) => w.i32(t.sec).u32(t.nanosec).str(frame);
const UNKNOWN_COV = [-1, 0, 0, 0, 0, 0, 0, 0, 0];

export const encodeClock = (t: Time) => new CdrWriter(16).i32(t.sec).u32(t.nanosec).bytes();

export function encodeImu(m: { stamp: Time; frame: string; gyro: ArrayLike<number>; accel: ArrayLike<number>; gyroCov: number; accelCov: number }) {
  const w = new CdrWriter(400);
  header(w, m.stamp, m.frame);
  w.f64s([0, 0, 0, 1]).f64s(UNKNOWN_COV); // sin orientación estimada (covarianza[0] = −1)
  w.f64s(m.gyro).f64s([m.gyroCov, 0, 0, 0, m.gyroCov, 0, 0, 0, m.gyroCov]);
  w.f64s(m.accel).f64s([m.accelCov, 0, 0, 0, m.accelCov, 0, 0, 0, m.accelCov]);
  return w.bytes();
}

export interface Tf {
  stamp: Time;
  parent: string;
  child: string;
  p: ArrayLike<number>;
  /** Cuaternión en orden ROS: x, y, z, w. */
  q: ArrayLike<number>;
}
export function encodeTf(tfs: Tf[]) {
  const w = new CdrWriter(128 * tfs.length + 8);
  w.u32(tfs.length);
  for (const t of tfs) {
    header(w, t.stamp, t.parent);
    w.str(t.child).f64s(t.p).f64s(t.q);
  }
  return w.bytes();
}

export function encodeLaserScan(m: { stamp: Time; frame: string; angleMin: number; angleInc: number; ranges: ArrayLike<number>; rangeMin: number; rangeMax: number; scanTime: number; intensidades?: ArrayLike<number> }) {
  const w = new CdrWriter(64 + 4 * m.ranges.length);
  header(w, m.stamp, m.frame);
  const angleMax = m.angleMin + m.angleInc * (m.ranges.length - 1);
  w.f32(m.angleMin).f32(angleMax).f32(m.angleInc).f32(m.scanTime / m.ranges.length).f32(m.scanTime).f32(m.rangeMin).f32(m.rangeMax);
  w.f32seq(Array.from(m.ranges, (r) => (Number.isFinite(r) ? r : Infinity))).f32seq(m.intensidades ? Array.from(m.intensidades) : []);
  return w.bytes();
}

export function encodeOdometry(m: { stamp: Time; frame: string; child: string; p: ArrayLike<number>; q: ArrayLike<number>; v: ArrayLike<number>; w: ArrayLike<number>; poseVar: number; twistVar: number }) {
  const w = new CdrWriter(800);
  header(w, m.stamp, m.frame);
  w.str(m.child).f64s(m.p).f64s(m.q);
  const cov = (s: number) => Array.from({ length: 36 }, (_, i) => (i % 7 === 0 ? s : 0));
  w.f64s(cov(m.poseVar)).f64s(m.v).f64s(m.w).f64s(cov(m.twistVar));
  return w.bytes();
}

export function encodePointStamped(m: { stamp: Time; frame: string; p: ArrayLike<number> }) {
  const w = new CdrWriter(64);
  header(w, m.stamp, m.frame);
  return w.f64s(m.p).bytes();
}

/** geometry_msgs/PoseStamped (cuaternión x, y, z, w). */
export function encodePoseStamped(m: { stamp: Time; frame: string; p: ArrayLike<number>; q: ArrayLike<number> }) {
  const w = new CdrWriter(96);
  header(w, m.stamp, m.frame);
  return w.f64s(m.p).f64s(m.q).bytes();
}

/** geometry_msgs/WrenchStamped (fuerza y par). */
export function encodeWrenchStamped(m: { stamp: Time; frame: string; force: ArrayLike<number>; torque: ArrayLike<number> }) {
  const w = new CdrWriter(96);
  header(w, m.stamp, m.frame);
  return w.f64s(m.force).f64s(m.torque).bytes();
}

/** sensor_msgs/Range (radiation_type 1 = infrarrojo: un ToF). */
export function encodeRange(m: { stamp: Time; frame: string; fov: number; min: number; max: number; range: number }) {
  const w = new CdrWriter(64);
  header(w, m.stamp, m.frame);
  return w.u8(1).f32(m.fov).f32(m.min).f32(m.max).f32(m.range).bytes();
}

export const encodeBool = (b: boolean) => new CdrWriter(8).u8(b ? 1 : 0).bytes();
export const decodeUInt16 = (b: Uint8Array) => new DataView(b.buffer, b.byteOffset, b.byteLength).getUint16(4, true);
export const decodeFloat32 = (b: Uint8Array) => new DataView(b.buffer, b.byteOffset, b.byteLength).getFloat32(4, true);
export const encodeUInt16 = (v: number) => new CdrWriter(8).u16(v).bytes();
export const encodeFloat32 = (v: number) => new CdrWriter(8).f32(v).bytes();

/** sensor_msgs/JointState. */
export function encodeJointState(m: { stamp: Time; names: string[]; position: number[]; velocity: number[]; effort: number[] }) {
  const w = new CdrWriter(64 + 40 * m.names.length);
  header(w, m.stamp, '');
  return w.strseq(m.names).f64seq(m.position).f64seq(m.velocity).f64seq(m.effort).bytes();
}

/** sensor_msgs/JointState recibido (p. ej. /joint_commands de ros2_control): sello en s. */
export function decodeJointState(b: Uint8Array): { stamp: number; names: string[]; position: number[]; velocity: number[]; effort: number[] } {
  const r = new CdrReader(b);
  const sec = r.i32();
  const nsec = r.u32();
  r.str();
  return { stamp: sec + nsec * 1e-9, names: r.strseq(), position: r.f64seq(), velocity: r.f64seq(), effort: r.f64seq() };
}

export interface TrajectoryPoint {
  positions: number[];
  velocities: number[];
  accelerations: number[];
  effort: number[];
  /** Tiempo desde el inicio de la trayectoria [s]. */
  t: number;
}
/** trajectory_msgs/JointTrajectory. */
export function decodeJointTrajectory(b: Uint8Array): { names: string[]; points: TrajectoryPoint[] } {
  const r = new CdrReader(b);
  r.i32();
  r.u32();
  r.str();
  const names = r.strseq();
  const n = r.u32();
  const points: TrajectoryPoint[] = [];
  for (let i = 0; i < n; i++) {
    const positions = r.f64seq();
    const velocities = r.f64seq();
    const accelerations = r.f64seq();
    const effort = r.f64seq();
    const sec = r.i32();
    const nsec = r.u32();
    points.push({ positions, velocities, accelerations, effort, t: sec + nsec * 1e-9 });
  }
  return { names, points };
}
export function encodeJointTrajectory(m: { names: string[]; points: TrajectoryPoint[] }) {
  const w = new CdrWriter(256);
  header(w, { sec: 0, nanosec: 0 }, '');
  w.strseq(m.names).u32(m.points.length);
  for (const p of m.points) {
    const t = toTime(p.t);
    w.f64seq(p.positions).f64seq(p.velocities).f64seq(p.accelerations).f64seq(p.effort).i32(t.sec).u32(t.nanosec);
  }
  return w.bytes();
}

/** sensor_msgs/NavSatFix: fijo GPS (estado STATUS_FIX, servicio GPS) con covarianza diagonal conocida. */
export function encodeNavSatFix(m: { stamp: Time; frame: string; lat: number; lon: number; alt: number; varH: number; varV: number }) {
  const w = new CdrWriter(160);
  header(w, m.stamp, m.frame);
  w.i8(0).u16(1); // status: STATUS_FIX = 0, service: SERVICE_GPS = 1
  w.f64(m.lat).f64(m.lon).f64(m.alt);
  w.f64s([m.varH, 0, 0, 0, m.varH, 0, 0, 0, m.varV]).u8(2); // COVARIANCE_TYPE_DIAGONAL_KNOWN
  return w.bytes();
}

/** sensor_msgs/Image en rgb8 (fila 0 arriba). */
export function encodeImage(m: { stamp: Time; frame: string; width: number; height: number; rgb: Uint8Array }) {
  const w = new CdrWriter(64 + m.rgb.length);
  header(w, m.stamp, m.frame);
  w.u32(m.height).u32(m.width).str('rgb8').u8(0).u32(m.width * 3);
  w.u32(m.rgb.length);
  w.raw(m.rgb);
  return w.bytes();
}

/**
 * sensor_msgs/Image con cualquier codificación: «32FC1» (profundidad en m, NaN = sin medida), «16UC1» (etiquetas),
 * «rgb8»… `datos` son los bytes de las filas, de arriba abajo; `paso`, los bytes por fila.
 */
export function encodeImageCruda(m: { stamp: Time; frame: string; width: number; height: number; encoding: string; paso: number; datos: Uint8Array }) {
  const w = new CdrWriter(64 + m.datos.length);
  header(w, m.stamp, m.frame);
  w.u32(m.height).u32(m.width).str(m.encoding).u8(0).u32(m.paso);
  w.u32(m.datos.length);
  w.raw(m.datos);
  return w.bytes();
}

/**
 * sensor_msgs/PointCloud2 desordenada (height = 1): campos x, y, z, intensity (float32) y ring (uint16), como la del
 * driver de Velodyne; con `reflectividad` y `ambiente`, además reflectivity, ambient (uint16) y range (uint32, mm),
 * como la de ouster-ros. Los puntos sin eco se quitan (is_dense = true).
 */
export function encodePointCloud2(m: { stamp: Time; frame: string; xyz: Float32Array; canal: Uint16Array; intensidad?: Float32Array; reflectividad?: Uint16Array; ambiente?: Uint16Array }) {
  const n = m.canal.length;
  const ouster = !!(m.reflectividad && m.ambiente);
  const PASO = ouster ? 28 : 20;
  const datos = new ArrayBuffer(PASO * n);
  const dv = new DataView(datos);
  let k = 0;
  for (let i = 0; i < n; i++) {
    const x = m.xyz[3 * i];
    if (!Number.isFinite(x)) continue;
    const o = PASO * k;
    dv.setFloat32(o, x, true);
    dv.setFloat32(o + 4, m.xyz[3 * i + 1], true);
    dv.setFloat32(o + 8, m.xyz[3 * i + 2], true);
    dv.setFloat32(o + 12, m.intensidad ? m.intensidad[i] : 0, true);
    dv.setUint16(o + 16, m.canal[i], true);
    if (ouster) {
      dv.setUint16(o + 18, m.reflectividad![i], true);
      dv.setUint16(o + 20, m.ambiente![i], true);
      dv.setUint32(o + 24, Math.round(1000 * Math.hypot(x, m.xyz[3 * i + 1], m.xyz[3 * i + 2])), true);
    }
    k++;
  }
  const w = new CdrWriter(320 + PASO * k);
  header(w, m.stamp, m.frame);
  w.u32(1).u32(k); // height, width
  // fields: name, offset, datatype (7 = FLOAT32, 4 = UINT16, 6 = UINT32), count
  const campos: [string, number, number][] = [['x', 0, 7], ['y', 4, 7], ['z', 8, 7], ['intensity', 12, 7], ['ring', 16, 4]];
  if (ouster) campos.push(['reflectivity', 18, 4], ['ambient', 20, 4], ['range', 24, 6]);
  w.u32(campos.length);
  for (const [nombre, off, tipo] of campos) w.str(nombre).u32(off).u8(tipo).u32(1);
  w.u8(0); // is_bigendian
  w.u32(PASO).u32(PASO * k); // point_step, row_step
  w.u32(PASO * k).raw(new Uint8Array(datos, 0, PASO * k));
  w.u8(1); // is_dense
  return w.bytes();
}

/** sensor_msgs/CameraInfo con el modelo plumb_bob (Brown-Conrady: k1, k2, p1, p2, k3). */
export function encodeCameraInfo(m: { stamp: Time; frame: string; width: number; height: number; fx: number; fy: number; cx: number; cy: number; dist: ArrayLike<number> }) {
  const w = new CdrWriter(512);
  header(w, m.stamp, m.frame);
  w.u32(m.height).u32(m.width).str('plumb_bob');
  w.u32(m.dist.length).f64s(m.dist);
  w.f64s([m.fx, 0, m.cx, 0, m.fy, m.cy, 0, 0, 1]); // K
  w.f64s([1, 0, 0, 0, 1, 0, 0, 0, 1]); // R
  w.f64s([m.fx, 0, m.cx, 0, 0, m.fy, m.cy, 0, 0, 0, 1, 0]); // P
  w.u32(0).u32(0); // binning
  w.u32(0).u32(0).u32(0).u32(0).u8(0); // roi
  return w.bytes();
}

export function decodeTwist(b: Uint8Array) {
  const r = new CdrReader(b);
  return { linear: [r.f64(), r.f64(), r.f64()], angular: [r.f64(), r.f64(), r.f64()] };
}
/** geometry_msgs/TwistStamped: cabecera (que se descarta) + Twist. */
export function decodeTwistStamped(b: Uint8Array) {
  const r = new CdrReader(b);
  r.i32();
  r.u32();
  r.str();
  return { linear: [r.f64(), r.f64(), r.f64()], angular: [r.f64(), r.f64(), r.f64()] };
}
export function encodeTwistStamped(t: { stamp: Time; frame: string; linear: number[]; angular: number[] }) {
  const w = new CdrWriter(96);
  header(w, t.stamp, t.frame);
  return w.f64s(t.linear).f64s(t.angular).bytes();
}

export function encodeTwist(t: { linear: number[]; angular: number[] }) {
  return new CdrWriter(56).f64s(t.linear).f64s(t.angular).bytes();
}

/** geometry_msgs/QuaternionStamped (x, y, z, w). */
export function encodeQuaternionStamped(m: { stamp: Time; frame: string; q: ArrayLike<number> }) {
  const w = new CdrWriter(80);
  header(w, m.stamp, m.frame);
  return w.f64s(m.q).bytes();
}

/** geometry_msgs/Vector3Stamped. */
export function encodeVector3Stamped(m: { stamp: Time; frame: string; v: ArrayLike<number> }) {
  const w = new CdrWriter(72);
  header(w, m.stamp, m.frame);
  return w.f64s(m.v).bytes();
}

/** sensor_msgs/MagneticField [T], con la covarianza diagonal. */
/** sensor_msgs/Temperature: temperatura [°C] y su varianza. */
export function encodeTemperature(m: { stamp: Time; frame: string; temperatura: number; varianza: number }) {
  const w = new CdrWriter(96);
  header(w, m.stamp, m.frame);
  w.f64(m.temperatura).f64(m.varianza);
  return w.bytes();
}

/** sensor_msgs/FluidPressure: presión [Pa] y su varianza. */
export function encodeFluidPressure(m: { stamp: Time; frame: string; presion: number; varianza: number }) {
  const w = new CdrWriter(96);
  header(w, m.stamp, m.frame);
  w.f64(m.presion).f64(m.varianza);
  return w.bytes();
}

export function encodeMagneticField(m: { stamp: Time; frame: string; b: ArrayLike<number>; varianza: number }) {
  const w = new CdrWriter(160);
  header(w, m.stamp, m.frame);
  const c = m.varianza;
  return w.f64s(m.b).f64s([c, 0, 0, 0, c, 0, 0, 0, c]).bytes();
}

/** geometry_msgs/Vector3. */
/** geometry_msgs/PoseStamped: frame_id, posición y cuaternión (x, y, z, w). */
export function decodePoseStamped(b: Uint8Array): { frame: string; p: [number, number, number]; q: [number, number, number, number] } {
  const r = new CdrReader(b);
  r.i32();
  r.u32();
  const frame = r.str();
  return { frame, p: [r.f64(), r.f64(), r.f64()], q: [r.f64(), r.f64(), r.f64(), r.f64()] };
}

export function decodeVector3(b: Uint8Array): [number, number, number] {
  const r = new CdrReader(b);
  return [r.f64(), r.f64(), r.f64()];
}
export const encodeVector3 = (v: ArrayLike<number>) => new CdrWriter(32).f64s(v).bytes();

/** std_msgs/String. */
export const decodeString = (b: Uint8Array) => new CdrReader(b).str();
export const encodeString = (s: string) => new CdrWriter(16 + 4 * s.length).str(s).bytes();

/** Lectura de Time/Clock (para pruebas y para el puente). */
export function decodeClock(b: Uint8Array): Time {
  const r = new CdrReader(b);
  return { sec: r.i32(), nanosec: r.u32() };
}
