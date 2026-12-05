// Worker de la cámara renderizada: Three.js en un OffscreenCanvas, aparte de la física. El render y la lectura
// de píxeles (readPixels espera a la GPU) tardan milisegundos; en el Worker de física retrasaban los pasos
// siguientes (jitter de decenas de ms). Aquí no frenan a nadie: la imagen lleva el sello del instante simulado
// en que se tomó la pose, y llega unos ms de pared después, como en una cámara real.
import * as THREE from 'three';
import { buildScene, GeomInfo, placeMeshes } from './view/meshes';
import { DEFAULT_CAMERA, RenderedCamera } from './view/camera';
import { CamaraRgbd, FICHA_RGBD, PROFUNDIDAD_RGBD, RGBD } from './view/rgbd';
import { mensajesRgbd } from './sensores/rgbd';
import { RuidoProfundidad } from './core/profundidad';
import { SensorColor, colorDesdeParametros } from './core/camaraColor';
import { Rng } from './core/rng';
import type { RosBridge } from './ros/bridge';


export type ACamara =
  | { t: 'escena'; geoms: GeomInfo[]; rgbd?: boolean }
  /**
   * Puente ROS propio de la cámara (nodo «darsena_camara»): las imágenes RGB-D (~3 MB por foto) salen de aquí, no
   * del Worker de física, para que codificarlas y enviarlas no le quite tiempo a la física.
   */
  | { t: 'ros'; url: string | null }
  /** Hashes de tipo que ya conoce el Worker de física (esta sesión no siempre los aprende sola). */
  | { t: 'hashes'; mapa: Record<string, string> }
  /** Reasignación de topics del escenario (también para las imágenes). */
  | { t: 'remap'; mapa: Record<string, string> }
  /**
   * Foto RGB-D: la profundidad se corrompe con el Rng de (semilla, n) y, si viene `verdad` (profundidad exacta
   * calculada con rayos de MuJoCo en algunos píxeles), se compara con el render antes del ruido.
   */
  | { t: 'rgbd'; stamp: number; escena?: number; xpos: Float64Array; xmat: Float64Array; p: number[]; R: Float64Array; w?: number[]; semilla: number; n: number; verdad?: { px: number[]; z: number[] }; vista?: 'color' | 'profundidad' | 'etiquetas' }
  | { t: 'foto'; stamp: number; escena?: number; xpos: Float64Array; xmat: Float64Array; p: number[]; R: Float64Array; luz?: Luz };
/**
 * Luz del Sol en órbita (escena orbita_real): dirección hacia el Sol en el mundo (LVLH) y fracción iluminada
 * (0 en la sombra de la Tierra). Sin atmósfera no hay luz difusa: solo un poco de luz de la Tierra.
 */
export interface Luz {
  sol: number[];
  iluminacion: number;
}
export type DeCamara =
  | { t: 'foto'; stamp: number; escena?: number; width: number; height: number; pixels: Uint8Array; rgb: Uint8Array; ms: number }
  | {
      t: 'rgbd';
      stamp: number;
      escena?: number;
      width: number;
      height: number;
      rgba: Uint8Array;
      profundidad: Float32Array;
      etiquetas: Uint16Array;
      ms: number;
      /** Desglose: render y lectura de los tres pases (con la vuelta de filas) y ruido de profundidad [ms]. */
      msCaptura?: number;
      /** Estado del puente ROS de la cámara (para el panel). */
      ros?: string;
      msRuido?: number;
      /** Vista previa en RGBA (filas de arriba abajo), solo en algunas fotos: se calcula aquí para no cargar la física. */
      previa?: Uint8ClampedArray;
      /** Error del render frente a los rayos de MuJoCo (sin ruido) [m]. */
      error?: { media: number; max: number; n: number };
    };

let rig: { renderer: THREE.WebGLRenderer; scene: THREE.Scene; meshes: THREE.Mesh[]; rcam: RenderedCamera; luces: ReturnType<typeof buildScene>['luces']; rgbd: CamaraRgbd | null } | null = null;

/** Tablas de ruido de profundidad de la escena actual (se rehacen si cambia la semilla). */
let ruido: { semilla: number; r: RuidoProfundidad } | null = null;
let ros: RosBridge | null = null;
let remap: Record<string, string> = {};

/**
 * Publica una foto RGB-D con el contrato del driver de la cámara del catálogo (D435: los mismos topics, marcos y
 * codificaciones que realsense2_camera) y, una vez por segundo, sus TF estáticas (el puente no tiene QoS
 * «transient local»: así las recibe también quien llegue tarde).
 */
let fotosRgbd = 0;
function publicarRgbd(stamp: number, f: { rgba: Uint8Array; profundidad: Float32Array; etiquetas: Uint16Array }) {
  if (!ros) return;
  const ns = BigInt(Math.round(stamp * 1e9));
  for (const m of mensajesRgbd(FICHA_RGBD, RGBD, { stamp, ...f }, { tfEstaticas: fotosRgbd++ % 30 === 0 })) void ros.publish(m.topic, m.dds, m.payload, ns);
}

/** Color, profundidad (cerca claro; 5 m o más, negro) o etiquetas (un color por número) en RGBA. */
function vistaPrevia(f: { rgba: Uint8Array; profundidad: Float32Array; etiquetas: Uint16Array }, vista: 'color' | 'profundidad' | 'etiquetas') {
  const n = f.etiquetas.length;
  const out = new Uint8ClampedArray(4 * n);
  for (let i = 0; i < n; i++) {
    const o = 4 * i;
    if (vista === 'color') {
      out[o] = f.rgba[o];
      out[o + 1] = f.rgba[o + 1];
      out[o + 2] = f.rgba[o + 2];
    } else if (vista === 'profundidad') {
      const z = f.profundidad[i];
      out[o] = out[o + 1] = out[o + 2] = Number.isFinite(z) ? 255 - z * 50 : 0;
    } else {
      const e = f.etiquetas[i];
      if (e) [out[o], out[o + 1], out[o + 2]] = [(e * 97) % 256, (e * 57) % 256, (e * 151) % 256];
    }
    out[o + 3] = 255;
  }
  return out;
}

// en cola: una foto RGB-D espera a sus lecturas de la GPU y otra no debe empezar a dibujar mientras tanto
let cola = Promise.resolve();
self.onmessage = (e: MessageEvent<ACamara>) => {
  cola = cola.then(() => atender(e.data)).catch((err) => (self as unknown as Worker).postMessage({ t: 'error', msg: `cámara: ${String((err as Error)?.message ?? err)}` }));
};

async function atender(m: ACamara) {
  if (m.t === 'hashes') {
    ros?.hashes.merge(m.mapa);
    return;
  }
  if (m.t === 'remap') {
    remap = m.mapa;
    await ros?.reasignar(remap);
    return;
  }
  if (m.t === 'ros') {
    await ros?.close();
    ros = null;
    if (m.url) {
      const { RosBridge } = await import('./ros/bridge');
      const b = new RosBridge({ url: m.url, node: 'darsena_camara' });
      await b.connect();
      await b.reasignar(remap);
      ros = b;
    }
    return;
  }
  if (m.t === 'escena') {
    rig?.renderer.dispose();
    const renderer = new THREE.WebGLRenderer({ canvas: new OffscreenCanvas(DEFAULT_CAMERA.width, DEFAULT_CAMERA.height) as unknown as HTMLCanvasElement, powerPreference: 'high-performance' });
    const built = buildScene(m.geoms);
    rig = { renderer, scene: built.scene, meshes: built.meshes, rcam: new RenderedCamera(DEFAULT_CAMERA), luces: built.luces, rgbd: m.rgbd ? new CamaraRgbd(RGBD, m.geoms.length) : null };
  } else if (m.t === 'rgbd' && rig?.rgbd) {
    const t0 = performance.now();
    placeMeshes(rig.meshes, m.xpos, m.xmat);
    rig.rgbd.setPose(m.p, m.R);
    // sensor de color (hito 17), en la GPU: exposición automática, ruido de disparo y de lectura, rolling shutter y
    // desenfoque con la velocidad angular de la cámara
    rig.rgbd.sensor ??= new SensorColor(colorDesdeParametros(FICHA_RGBD.parametros.color as Record<string, unknown>));
    const f = rig.rgbd.capture(rig.renderer, rig.scene, rig.meshes, m.w ?? [0, 0, 0], m.n);
    const tCaptura = performance.now() - t0;
    let error: { media: number; max: number; n: number } | undefined;
    if (m.verdad) {
      let s = 0;
      let mx = 0;
      let n = 0;
      m.verdad.px.forEach((i, k) => {
        const z = f.profundidad[i];
        const v = m.verdad!.z[k];
        if (!(z > 0) || !(v > 0)) return;
        const e = Math.abs(z - v);
        s += e;
        mx = Math.max(mx, e);
        n++;
      });
      error = { media: n ? s / n : NaN, max: mx, n };
    }
    const tR = performance.now();
    if (!ruido || ruido.semilla !== m.semilla) ruido = { semilla: m.semilla, r: new RuidoProfundidad(new Rng(m.semilla).fork('rgbd/tablas'), PROFUNDIDAD_RGBD) };
    ruido.r.aplicar(f.profundidad, new Rng(m.semilla).fork(`rgbd/${m.n}`));
    const tRuido = performance.now() - tR;
    const previa = m.vista && m.n % 3 === 0 ? vistaPrevia(f, m.vista) : undefined; // 10 Hz basta para mirarla
    publicarRgbd(m.stamp, f);
    const r: DeCamara = { t: 'rgbd', stamp: m.stamp, escena: m.escena, width: RGBD.width, height: RGBD.height, ...f, ms: performance.now() - t0, msCaptura: tCaptura, msRuido: tRuido, error, previa, ros: ros ? (({ sent, pending }) => `ROS cámara: ${sent} enviados${pending.length ? `, sin hash: ${pending.map((p) => p.split('::')[3]).join(' ')}` : ''}`)(ros.status()) : undefined };
    (self as unknown as Worker).postMessage(r, [f.rgba.buffer, f.profundidad.buffer, f.etiquetas.buffer, ...(previa ? [previa.buffer] : [])]);
  } else if (m.t === 'foto' && rig) {
    const t0 = performance.now();
    placeMeshes(rig.meshes, m.xpos, m.xmat);
    if (m.luz) {
      // espacio: fondo negro, el Sol como única luz fuerte (de lejos: rayos paralelos) y un 3 % de luz terrestre
      rig.scene.background = new THREE.Color(0x000000);
      rig.luces.sol.position.set(m.luz.sol[0] * 100, m.luz.sol[1] * 100, m.luz.sol[2] * 100);
      rig.luces.sol.intensity = 3 * m.luz.iluminacion;
      rig.luces.cielo.intensity = 0.03;
    }
    rig.rcam.setPose(m.p, m.R);
    rig.rcam.capture(rig.renderer, rig.scene);
    const pixels = Uint8Array.from(rig.rcam.pixels);
    const rgb = rig.rcam.rgb();
    const r: DeCamara = { t: 'foto', stamp: m.stamp, escena: m.escena, width: rig.rcam.m.width, height: rig.rcam.m.height, pixels, rgb, ms: performance.now() - t0 };
    (self as unknown as Worker).postMessage(r, [pixels.buffer, rgb.buffer]);
  }
}
