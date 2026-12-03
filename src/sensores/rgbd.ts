// Mensajes de una cámara RGB-D del catálogo (hito 15), con el contrato de su driver: los topics, los marcos y las
// codificaciones salen de la ficha (sensores/<id>.json), no del código. Para una D435, lo mismo que
// realsense2_camera: color rgb8, profundidad 16UC1 en milímetros (0 = sin medida) y sus camera_info, cada uno en
// su marco óptico, y las TF estáticas de la cámara.
import { encodeCameraInfo, encodeImageCruda, encodeTf, toTime } from '../ros/msgs';
import { tipoDds, type FichaSensor, type Intrinsecos } from './catalogo';

export interface MensajeRos {
  topic: string;
  /** Tipo ROS 2 («sensor_msgs/msg/Image») y su nombre DDS. */
  tipo: string;
  dds: string;
  payload: Uint8Array;
}

/** TF estáticas de la cámara: camara_link → <flujo>_frame → <flujo>_optical_frame (z delante, x derecha, y abajo). */
export function tfCamara(ficha: FichaSensor, stamp: number) {
  const marcos = ficha.ros.marcos ?? [];
  const base = marcos.find((m) => m.endsWith('_link'));
  const st = toTime(stamp);
  // del marco de la cámara (x delante, z arriba) al óptico: giro de −90° en z y −90° en x → q = (−½, ½, −½, ½)
  const optico: [number, number, number, number] = [-0.5, 0.5, -0.5, 0.5];
  const tfs = [];
  for (const m of marcos) {
    if (m === base || m.endsWith('_optical_frame')) continue;
    tfs.push({ stamp: st, parent: base!, child: m, p: [0, 0, 0], q: [0, 0, 0, 1] });
    const opt = m.replace(/_frame$/, '_optical_frame');
    if (marcos.includes(opt)) tfs.push({ stamp: st, parent: m, child: opt, p: [0, 0, 0], q: optico });
  }
  return tfs;
}

/**
 * Una foto RGB-D en los mensajes de su driver. `rgba` y `profundidad` [m, NaN o 0 = sin medida] van por filas de
 * arriba abajo. La profundidad se registra al color (mismo render), como con align_depth.
 */
export function mensajesRgbd(
  ficha: FichaSensor,
  intr: Intrinsecos,
  f: { stamp: number; rgba: Uint8Array; profundidad: Float32Array; etiquetas?: Uint16Array },
  opciones: { tfEstaticas?: boolean } = {},
): MensajeRos[] {
  const { width: w, height: h } = intr;
  const st = toTime(f.stamp);
  const out: MensajeRos[] = [];
  const poner = (topic: string, tipo: string, payload: Uint8Array) => out.push({ topic, tipo, dds: tipoDds(tipo), payload });
  for (const t of ficha.ros.topics) {
    const frame = t.frame_id ?? '';
    if (t.rol === 'color') {
      let datos: Uint8Array;
      let canales = 3;
      if (t.encoding === 'rgba8') [datos, canales] = [f.rgba, 4];
      else if (t.encoding === 'bgra8') {
        datos = new Uint8Array(f.rgba.length);
        for (let i = 0; i < datos.length; i += 4) [datos[i], datos[i + 1], datos[i + 2], datos[i + 3]] = [f.rgba[i + 2], f.rgba[i + 1], f.rgba[i], 255];
        canales = 4;
      } else {
        // rgb8 (o bgr8)
        const bgr = t.encoding === 'bgr8';
        datos = new Uint8Array(w * h * 3);
        for (let i = 0, j = 0; j < datos.length; i += 4, j += 3) {
          datos[j] = f.rgba[bgr ? i + 2 : i];
          datos[j + 1] = f.rgba[i + 1];
          datos[j + 2] = f.rgba[bgr ? i : i + 2];
        }
      }
      poner(t.nombre, t.tipo, encodeImageCruda({ stamp: st, frame, width: w, height: h, encoding: t.encoding ?? 'rgb8', paso: canales * w, datos }));
    } else if (t.rol === 'profundidad') {
      if (t.encoding === '32FC1') {
        poner(t.nombre, t.tipo, encodeImageCruda({ stamp: st, frame, width: w, height: h, encoding: '32FC1', paso: 4 * w, datos: new Uint8Array(f.profundidad.buffer, f.profundidad.byteOffset, f.profundidad.byteLength) }));
      } else {
        // 16UC1 en milímetros, 0 = sin medida (Z16 de RealSense)
        const mm = new Uint16Array(w * h);
        for (let i = 0; i < mm.length; i++) {
          const z = f.profundidad[i];
          mm[i] = Number.isFinite(z) && z > 0 ? Math.min(65535, Math.round(z * 1000)) : 0;
        }
        poner(t.nombre, t.tipo, encodeImageCruda({ stamp: st, frame, width: w, height: h, encoding: '16UC1', paso: 2 * w, datos: new Uint8Array(mm.buffer) }));
      }
    } else if (t.rol === 'info_color' || t.rol === 'info_profundidad') {
      poner(t.nombre, t.tipo, encodeCameraInfo({ stamp: st, frame, width: w, height: h, fx: intr.fx, fy: intr.fy, cx: intr.cx, cy: intr.cy, dist: [0, 0, 0, 0, 0] }));
    } else if (t.rol === 'tf_static' && opciones.tfEstaticas) {
      poner(t.nombre, t.tipo, encodeTf(tfCamara(ficha, f.stamp)));
    }
  }
  // segmentación (no la tiene el driver real: es un extra de Dársena para datos sintéticos)
  if (f.etiquetas) {
    const base = ficha.ros.topics.find((t) => t.rol === 'color')?.nombre.replace(/\/color\/.*$/, '') ?? '/rgbd';
    poner(`${base}/darsena/etiquetas`, 'sensor_msgs/msg/Image', encodeImageCruda({ stamp: st, frame: ficha.ros.topics.find((t) => t.rol === 'color')?.frame_id ?? '', width: w, height: h, encoding: '16UC1', paso: 2 * w, datos: new Uint8Array(f.etiquetas.buffer, f.etiquetas.byteOffset, f.etiquetas.byteLength) }));
  }
  return out;
}
