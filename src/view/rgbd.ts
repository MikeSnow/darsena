// Cámara RGB-D (hito 9), renderizada en el Worker de la cámara con WebGL2:
//   color         RGB de 8 bits (imagen rectificada, sin distorsión, como la salida de una D435);
//   profundidad   distancia a lo largo del eje óptico [m], de un render target de coma flotante (exacta: el ruido
//                 se añade después con el modelo de src/core/profundidad.ts);
//   segmentación  id del geom de MuJoCo + 1 en cada píxel (0 = nada), para datos sintéticos etiquetados.
// Las tres salen del mismo instante y la misma pose.
import * as THREE from 'three';
import d435 from '../../sensores/d435.json';
import { rgbdDesdeParametros, type FichaSensor } from '../sensores/catalogo';
import type { SensorColor } from '../core/camaraColor';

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
export const ESTEREO_RGBD = parametrosRgbd.estereo;

// Estéreo activo en la GPU (hito 17): el modelo de mascaraEstereo (src/core/profundidad.ts, el de los tests) sobre los
// renders de profundidad del imager izquierdo y del derecho y la luminancia del color: sombras de la línea base y
// píxeles sin textura (la propia más la del proyector) que no se emparejan.
const ESTEREO_FRAG = /* glsl */ `precision highp float;
uniform sampler2D uZ, uZDer, uColor; uniform vec2 uTam; uniform float uFx, uB, uProy, uAlcance, uUmbral, uSemilla;
varying vec2 vUv;
float hash(vec3 p) { p = fract(p * vec3(0.1031, 0.1030, 0.0973)); p += dot(p, p.yxz + 33.33); return fract((p.x + p.y) * p.z); }
float lum(vec2 uv) { vec3 c = texture2D(uColor, uv).rgb; return dot(c, vec3(0.2126, 0.7152, 0.0722)); }
void main() {
  vec2 uv = gl_FragCoord.xy / uTam;
  float z = texture2D(uZ, uv).r;
  if (z <= 0.0) { gl_FragColor = vec4(0.0); return; }
  // sombra: el punto en el imager derecho (b a la derecha): u − fx·b/z
  float ur = floor(gl_FragCoord.x - uFx * uB / z) + 0.5;
  float zr = ur >= 0.0 ? texture2D(uZDer, vec2(ur / uTam.x, uv.y)).r : 0.0;
  bool fuera = ur < 0.0 || (zr > 0.0 && zr < z * 0.99 - 0.005);
  if (!fuera) {
    vec2 d = 1.0 / uTam;
    float t = abs(lum(uv + vec2(d.x, 0.0)) - lum(uv - vec2(d.x, 0.0))) + abs(lum(uv + vec2(0.0, d.y)) - lum(uv - vec2(0.0, d.y)));
    t += uProy * uUmbral * (uAlcance / z) * (uAlcance / z);
    if (t < uUmbral && hash(vec3(gl_FragCoord.xy, uSemilla)) > t / uUmbral) fuera = true;
  }
  gl_FragColor = vec4(fuera ? 0.0 : z, 0.0, 0.0, 1.0);
}`;

const PROF_VERT = /* glsl */ `varying float vZ; void main() { vec4 mv = modelViewMatrix * vec4(position, 1.0); vZ = -mv.z; gl_Position = projectionMatrix * mv; }`;
const PROF_FRAG = /* glsl */ `precision highp float; varying float vZ; void main() { gl_FragColor = vec4(vZ, 0.0, 0.0, 1.0); }`;

// Sensor de color en la GPU (hito 17): el modelo de src/core/camaraColor.ts (el de los tests) en un pase de pantalla
// completa sobre el render: rolling shutter y desenfoque (muestras a lo largo del trazo), electrones, ruido de disparo
// y de lectura (gaussiana de σ² = e + σ_r², con un hash del píxel, el canal y la foto), ganancia y saturación.
const SENSOR_VERT = /* glsl */ `varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }`;
const SENSOR_FRAG = /* glsl */ `precision highp float;
uniform sampler2D uTex; uniform vec2 uTam; uniform float uK, uEscala, uLectura, uPozo, uTLinea, uSemilla, uMuestras;
uniform vec2 uDespl, uTrazo; varying vec2 vUv;
float hash(vec3 p) { p = fract(p * vec3(0.1031, 0.1030, 0.0973)); p += dot(p, p.yxz + 33.33); return fract((p.x + p.y) * p.z); }
void main() {
  // fila de la imagen (de arriba abajo), la que lee este píxel con el obturador de cortina
  vec2 px = vec2(gl_FragCoord.x, uTam.y - gl_FragCoord.y);
  vec2 c = px + uDespl * ((px.y - uTam.y * 0.5) * uTLinea);
  vec3 L = vec3(0.0);
  for (int s = 0; s < 8; s++) {
    if (float(s) >= uMuestras) break;
    vec2 q = c + uTrazo * (uMuestras > 1.0 ? float(s) / (uMuestras - 1.0) - 0.5 : 0.0);
    L += texture2D(uTex, vec2(q.x / uTam.x, 1.0 - q.y / uTam.y)).rgb;
  }
  L /= uMuestras;
  vec3 e = min(vec3(uPozo), L * uK);
  // tres normales: un Box-Muller da dos; la tercera, de otro par
  float u1 = max(hash(vec3(px, uSemilla)), 1e-6);
  float u2 = hash(vec3(px.yx, uSemilla + 17.0));
  float u3 = max(hash(vec3(px + 0.5, uSemilla + 31.0)), 1e-6);
  float u4 = hash(vec3(px.yx + 0.25, uSemilla + 47.0));
  float r1 = sqrt(-2.0 * log(u1));
  vec3 n = vec3(r1 * cos(6.2831853 * u2), r1 * sin(6.2831853 * u2), sqrt(-2.0 * log(u3)) * cos(6.2831853 * u4));
  vec3 sal = (e + sqrt(e + uLectura * uLectura) * n) * (uEscala / 255.0);
  gl_FragColor = vec4(clamp(sal, 0.0, 1.0), 1.0);
}`;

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
  /** Sensor de color (hito 17), en la GPU; null: el render tal cual. */
  sensor: SensorColor | null = null;
  private readonly rtSensor: THREE.WebGLRenderTarget;
  private readonly matSensor: THREE.ShaderMaterial;
  private readonly escenaSensor = new THREE.Scene();
  /** Estéreo activo (sombras y textura); null: profundidad del render tal cual. */
  private readonly estereo: { rtDer: THREE.WebGLRenderTarget; rtMasc: THREE.WebGLRenderTarget; mat: THREE.ShaderMaterial; escena: THREE.Scene; camDer: THREE.PerspectiveCamera; b: number } | null = null;
  private readonly camSensor = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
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
    this.rtSensor = new THREE.WebGLRenderTarget(m.width, m.height);
    this.matSensor = new THREE.ShaderMaterial({
      vertexShader: SENSOR_VERT,
      fragmentShader: SENSOR_FRAG,
      uniforms: {
        uTex: { value: this.rtColor.texture },
        uTam: { value: new THREE.Vector2(m.width, m.height) },
        uK: { value: 0 },
        uEscala: { value: 0 },
        uLectura: { value: 0 },
        uPozo: { value: 1 },
        uTLinea: { value: 0 },
        uSemilla: { value: 0 },
        uMuestras: { value: 1 },
        uDespl: { value: new THREE.Vector2() },
        uTrazo: { value: new THREE.Vector2() },
      },
      depthTest: false,
      depthWrite: false,
    });
    this.escenaSensor.add(new THREE.Mesh(new THREE.PlaneGeometry(2, 2), this.matSensor));
    if (ESTEREO_RGBD) {
      const e = ESTEREO_RGBD;
      const rtDer = new THREE.WebGLRenderTarget(m.width, m.height, { type: THREE.FloatType, format: THREE.RedFormat });
      const rtMasc = new THREE.WebGLRenderTarget(m.width, m.height, { type: THREE.FloatType, format: THREE.RedFormat });
      const mat = new THREE.ShaderMaterial({
        vertexShader: SENSOR_VERT,
        fragmentShader: ESTEREO_FRAG,
        uniforms: {
          uZ: { value: this.rtProf.texture },
          uZDer: { value: rtDer.texture },
          uColor: { value: this.rtColor.texture },
          uTam: { value: new THREE.Vector2(m.width, m.height) },
          uFx: { value: m.fx },
          uB: { value: e.lineaBase },
          uProy: { value: e.proyector ? 1 : 0 },
          uAlcance: { value: e.alcanceProyector },
          uUmbral: { value: e.umbralTextura },
          uSemilla: { value: 0 },
        },
        depthTest: false,
        depthWrite: false,
      });
      const escena = new THREE.Scene();
      escena.add(new THREE.Mesh(new THREE.PlaneGeometry(2, 2), mat));
      this.estereo = { rtDer, rtMasc, mat, escena, camDer: this.cam.clone(), b: e.lineaBase };
    }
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
  capture(renderer: THREE.WebGLRenderer, scene: THREE.Scene, meshes: THREE.Mesh[], omega: number[] = [0, 0, 0], foto = 0): FotoRgbd {
    const { width: w, height: h } = this.m;
    const prev = renderer.getRenderTarget();
    const fondo = scene.background;
    // color
    renderer.setRenderTarget(this.rtColor);
    renderer.render(scene, this.cam);
    if (this.sensor) {
      // pase del sensor de color en la GPU, con la exposición y la ganancia de la autoexposición
      const u = this.sensor.uniformes(omega, this.m.fx, this.m.fy);
      const U = this.matSensor.uniforms;
      U.uK.value = u.k; // el render llega en 0–1: e = L·k, como en el modelo de la CPU con L = v/255
      U.uEscala.value = u.escala;
      U.uLectura.value = u.lectura;
      U.uPozo.value = u.pozo;
      U.uTLinea.value = u.tiempoLinea;
      U.uSemilla.value = (foto % 997) + 0.5;
      (U.uDespl.value as THREE.Vector2).set(u.desplazamiento[0], u.desplazamiento[1]);
      (U.uTrazo.value as THREE.Vector2).set(u.trazo[0], u.trazo[1]);
      // muestras a lo largo del trazo: una por píxel de trazo, de 1 a 8 (quieta: una)
      U.uMuestras.value = Math.min(8, Math.max(1, Math.ceil(Math.hypot(u.trazo[0], u.trazo[1]))));
      renderer.setRenderTarget(this.rtSensor);
      renderer.render(this.escenaSensor, this.camSensor);
      renderer.readRenderTargetPixels(this.rtSensor, 0, 0, w, h, this.bufColor);
      // brillo medio (una muestra de cada 64 píxeles) para la autoexposición de la foto siguiente
      let suma = 0;
      let n = 0;
      for (let i = 0; i < this.bufColor.length; i += 256) {
        suma += this.bufColor[i] + this.bufColor[i + 1] + this.bufColor[i + 2];
        n += 3;
      }
      this.sensor.autoexponer(suma / (n * 255));
    } else renderer.readRenderTargetPixels(this.rtColor, 0, 0, w, h, this.bufColor);
    // profundidad y segmentación: sin fondo (0 = nada)
    scene.background = null;
    renderer.setClearColor(0x000000, 0);
    scene.overrideMaterial = this.matProf;
    renderer.setRenderTarget(this.rtProf);
    renderer.clear();
    renderer.render(scene, this.cam);
    if (this.estereo) {
      // imager derecho: la misma cámara, b a su derecha (+x local); y la máscara de estéreo
      const E = this.estereo;
      E.camDer.matrix.copy(this.cam.matrix).multiply(new THREE.Matrix4().makeTranslation(E.b, 0, 0));
      E.camDer.matrixAutoUpdate = false;
      E.camDer.matrixWorldNeedsUpdate = true;
      E.camDer.updateMatrixWorld(true);
      renderer.setRenderTarget(E.rtDer);
      renderer.clear();
      renderer.render(scene, E.camDer);
      scene.overrideMaterial = null;
      E.mat.uniforms.uSemilla.value = (foto % 991) + 0.5;
      renderer.setRenderTarget(E.rtMasc);
      renderer.render(E.escena, this.camSensor);
      renderer.readRenderTargetPixels(E.rtMasc, 0, 0, w, h, this.bufProf);
      scene.overrideMaterial = this.matProf;
    } else renderer.readRenderTargetPixels(this.rtProf, 0, 0, w, h, this.bufProf);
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
