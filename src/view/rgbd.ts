// Cámara RGB-D (hito 9), renderizada en el Worker de la cámara con WebGL2:
//   color         RGB de 8 bits (imagen rectificada, sin distorsión, como la salida de una D435);
//   profundidad   distancia a lo largo del eje óptico [m], de un render target de coma flotante (exacta: el ruido
//                 se añade después con el modelo de src/core/profundidad.ts);
//   segmentación  id del geom de MuJoCo + 1 en cada píxel (0 = nada), para datos sintéticos etiquetados.
// Las tres salen del mismo instante y la misma pose.
import * as THREE from 'three';
import d435 from '../../sensores/d435.json';
import { rgbdDesdeParametros, type FichaSensor } from '../sensores/catalogo';

export interface ModeloRgbd {
  width: number;
  height: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  near: number;
  far: number;
}
/** La cámara RGB-D de las escenas es una D435 del catálogo (sensores/d435.json): intrínsecos y ruido de su ficha. */
export const FICHA_RGBD = d435 as unknown as FichaSensor;
const parametrosRgbd = rgbdDesdeParametros(FICHA_RGBD.parametros);
export const RGBD: ModeloRgbd = { ...parametrosRgbd.intr, near: 0.05, far: 20 };
export const PROFUNDIDAD_RGBD = parametrosRgbd.prof;

const PROF_VERT = /* glsl */ `varying float vZ; void main() { vec4 mv = modelViewMatrix * vec4(position, 1.0); vZ = -mv.z; gl_Position = projectionMatrix * mv; }`;
const PROF_FRAG = /* glsl */ `precision highp float; varying float vZ; void main() { gl_FragColor = vec4(vZ, 0.0, 0.0, 1.0); }`;

export interface FotoRgbd {
  /** RGBA (alfa = 255), filas de arriba abajo: se publica como «rgba8» y se copia por filas enteras. */
  rgba: Uint8Array;
  /** Profundidad exacta [m] por píxel, filas de arriba abajo (0 = nada). */
  profundidad: Float32Array;
  /** id del geom + 1 por píxel, filas de arriba abajo (0 = nada). */
  etiquetas: Uint16Array;
}

export class CamaraRgbd {
  readonly cam: THREE.PerspectiveCamera;
  private readonly rtColor: THREE.WebGLRenderTarget;
  private readonly rtProf: THREE.WebGLRenderTarget;
  private readonly rtSeg: THREE.WebGLRenderTarget;
  private readonly matProf = new THREE.ShaderMaterial({ vertexShader: PROF_VERT, fragmentShader: PROF_FRAG, side: THREE.DoubleSide });
  private readonly matSeg: THREE.MeshBasicMaterial[];
  private readonly bufColor: Uint8Array;
  private readonly bufProf: Float32Array;
  private readonly bufSeg: Uint8Array;

  constructor(
    readonly m: ModeloRgbd,
    /** Número de geoms (una malla por geom, en el mismo orden). */
    nGeoms: number,
  ) {
    const fovY = 2 * Math.atan(m.height / 2 / m.fy) * (180 / Math.PI);
    this.cam = new THREE.PerspectiveCamera(fovY, m.width / m.height, m.near, m.far);
    this.rtColor = new THREE.WebGLRenderTarget(m.width, m.height);
    // un solo canal de 32 bits: se lee 4 veces menos que con RGBA
    this.rtProf = new THREE.WebGLRenderTarget(m.width, m.height, { type: THREE.FloatType, format: THREE.RedFormat });
    this.rtSeg = new THREE.WebGLRenderTarget(m.width, m.height);
    // etiqueta en los canales rojo (byte bajo) y verde (byte alto), sin luz ni gestión de color
    this.matSeg = Array.from({ length: nGeoms }, (_, i) => {
      const e = i + 1;
      return new THREE.MeshBasicMaterial({ color: new THREE.Color().setRGB((e & 255) / 255, (e >> 8) / 255, 0, THREE.LinearSRGBColorSpace), side: THREE.DoubleSide });
    });
    this.bufColor = new Uint8Array(m.width * m.height * 4);
    this.bufProf = new Float32Array(m.width * m.height);
    this.bufSeg = new Uint8Array(m.width * m.height * 4);
  }

  /** Coloca la cámara en el site (x adelante, y izquierda, z arriba), como RenderedCamera. */
  setPose(p: ArrayLike<number>, R: ArrayLike<number>) {
    const site = new THREE.Matrix4().set(R[0], R[1], R[2], p[0], R[3], R[4], R[5], p[1], R[6], R[7], R[8], p[2], 0, 0, 0, 1);
    const align = new THREE.Matrix4().set(0, 0, -1, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1);
    this.cam.matrixAutoUpdate = false;
    this.cam.matrix.copy(site.multiply(align));
    this.cam.matrixWorldNeedsUpdate = true;
    this.cam.updateMatrixWorld(true);
  }

  /** Los tres pases. `meshes[i]` es la malla del geom i. */
  capture(renderer: THREE.WebGLRenderer, scene: THREE.Scene, meshes: THREE.Mesh[]): FotoRgbd {
    const { width: w, height: h } = this.m;
    const prev = renderer.getRenderTarget();
    const fondo = scene.background;
    // color
    renderer.setRenderTarget(this.rtColor);
    renderer.render(scene, this.cam);
    renderer.readRenderTargetPixels(this.rtColor, 0, 0, w, h, this.bufColor);
    // profundidad y segmentación: sin fondo (0 = nada)
    scene.background = null;
    renderer.setClearColor(0x000000, 0);
    scene.overrideMaterial = this.matProf;
    renderer.setRenderTarget(this.rtProf);
    renderer.clear();
    renderer.render(scene, this.cam);
    renderer.readRenderTargetPixels(this.rtProf, 0, 0, w, h, this.bufProf);
    scene.overrideMaterial = null;
    const originales = meshes.map((x) => x.material);
    meshes.forEach((x, i) => (x.material = this.matSeg[i]));
    renderer.setRenderTarget(this.rtSeg);
    renderer.clear();
    renderer.render(scene, this.cam);
    renderer.readRenderTargetPixels(this.rtSeg, 0, 0, w, h, this.bufSeg);
    meshes.forEach((x, i) => (x.material = originales[i]));
    scene.background = fondo;
    renderer.setRenderTarget(prev);
    // WebGL devuelve la fila 0 abajo: se dan la vuelta (convención de sensor_msgs/Image), fila a fila
    const rgba = new Uint8Array(w * h * 4);
    const profundidad = new Float32Array(w * h);
    const etiquetas = new Uint16Array(w * h);
    const seg32 = new Uint32Array(this.bufSeg.buffer);
    for (let y = 0; y < h; y++) {
      const src = (h - 1 - y) * w;
      rgba.set(this.bufColor.subarray(4 * src, 4 * (src + w)), 4 * y * w);
      profundidad.set(this.bufProf.subarray(src, src + w), y * w);
      for (let x = 0; x < w; x++) etiquetas[y * w + x] = seg32[src + x] & 0xffff; // rojo = byte bajo, verde = alto
    }
    return { rgba, profundidad, etiquetas };
  }
}
