// Cámara renderizada: la escena vista desde el site de la cámara, con distorsión de Brown-Conrady y ruido de sensor
// aplicados en un shader. La distorsión usa el mismo modelo que la cámara de marcadores (src/core/sensors.ts).
import * as THREE from 'three';

export interface CameraModel {
  width: number;
  height: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  dist: [number, number, number, number, number];
  /** Ruido gaussiano por píxel (0–1 de la escala de intensidad). */
  noise: number;
}

export const DEFAULT_CAMERA: CameraModel = { width: 320, height: 240, fx: 220, fy: 220, cx: 160, cy: 120, dist: [-0.25, 0.08, 0, 0, 0], noise: 0.02 };

const VERT = /* glsl */ `varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }`;

// Para cada píxel de la imagen distorsionada busca de dónde viene en la imagen ideal (inversa por iteración de punto fijo).
const FRAG = /* glsl */ `
precision highp float;
uniform sampler2D ideal;
uniform vec2 f; uniform vec2 c; uniform vec2 size; uniform vec2 fIdeal; uniform vec2 cIdeal; uniform vec2 sizeIdeal;
uniform float k1; uniform float k2; uniform float p1; uniform float p2; uniform float k3;
uniform float noise; uniform float seed;
varying vec2 vUv;
vec2 distort(vec2 x) {
  float r2 = dot(x, x);
  float radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
  return x * radial + vec2(2.0 * p1 * x.x * x.y + p2 * (r2 + 2.0 * x.x * x.x), p1 * (r2 + 2.0 * x.y * x.y) + 2.0 * p2 * x.x * x.y);
}
float hash(vec2 p) { return fract(sin(dot(p, vec2(12.9898, 78.233)) + seed) * 43758.5453); }
void main() {
  vec2 px = vec2(vUv.x, 1.0 - vUv.y) * size;           // píxel (origen arriba a la izquierda)
  vec2 xd = (px - c) / f;                               // coordenadas normalizadas distorsionadas
  vec2 xu = xd;
  for (int i = 0; i < 8; i++) xu = xu + (xd - distort(xu)); // inversa iterativa
  vec2 pu = xu * fIdeal + cIdeal;                       // píxel en la imagen ideal (más grande, para cubrir bordes)
  vec2 uv = vec2(pu.x / sizeIdeal.x, 1.0 - pu.y / sizeIdeal.y);
  vec3 col = (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0) ? vec3(0.0) : texture2D(ideal, uv).rgb;
  // ruido gaussiano (Box-Muller) reproducible por fotograma
  float u1 = max(hash(px), 1e-6); float u2 = hash(px + 17.0);
  float g = sqrt(-2.0 * log(u1)) * cos(6.2831853 * u2);
  gl_FragColor = vec4(clamp(col + noise * g, 0.0, 1.0), 1.0);
}`;

export class RenderedCamera {
  readonly cam: THREE.PerspectiveCamera;
  private ideal: THREE.WebGLRenderTarget;
  private out: THREE.WebGLRenderTarget;
  private quad: THREE.Mesh;
  private quadScene = new THREE.Scene();
  private quadCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  private frame = 0;
  readonly pixels: Uint8Array;
  private readonly margin = 1.35; // la imagen ideal se renderiza con más campo para que la distorsión barril no deje negro

  constructor(readonly m: CameraModel) {
    const wI = Math.round(m.width * this.margin);
    const hI = Math.round(m.height * this.margin);
    const fovY = 2 * Math.atan((hI / 2) / m.fy) * (180 / Math.PI);
    this.cam = new THREE.PerspectiveCamera(fovY, wI / hI, 0.02, 60);
    this.ideal = new THREE.WebGLRenderTarget(wI, hI);
    this.out = new THREE.WebGLRenderTarget(m.width, m.height);
    const mat = new THREE.ShaderMaterial({
      vertexShader: VERT,
      fragmentShader: FRAG,
      uniforms: {
        ideal: { value: this.ideal.texture },
        f: { value: new THREE.Vector2(m.fx, m.fy) },
        c: { value: new THREE.Vector2(m.cx, m.cy) },
        size: { value: new THREE.Vector2(m.width, m.height) },
        fIdeal: { value: new THREE.Vector2(m.fx, m.fy) },
        cIdeal: { value: new THREE.Vector2(wI / 2, hI / 2) },
        sizeIdeal: { value: new THREE.Vector2(wI, hI) },
        k1: { value: m.dist[0] },
        k2: { value: m.dist[1] },
        p1: { value: m.dist[2] },
        p2: { value: m.dist[3] },
        k3: { value: m.dist[4] },
        noise: { value: m.noise },
        seed: { value: 0 },
      },
    });
    this.quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), mat);
    this.quadScene.add(this.quad);
    this.pixels = new Uint8Array(m.width * m.height * 4);
  }

  /** Coloca la cámara en el site (x adelante, y izquierda, z arriba): Three mira hacia −z con y arriba. */
  setPose(p: ArrayLike<number>, R: ArrayLike<number>) {
    const site = new THREE.Matrix4().set(R[0], R[1], R[2], p[0], R[3], R[4], R[5], p[1], R[6], R[7], R[8], p[2], 0, 0, 0, 1);
    // ejes de la cámara Three en el marco del site: x_cam = −y_site, y_cam = z_site, z_cam = −x_site
    const align = new THREE.Matrix4().set(0, 0, -1, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1);
    this.cam.matrixAutoUpdate = false;
    this.cam.matrix.copy(site.multiply(align));
    this.cam.matrixWorldNeedsUpdate = true;
    this.cam.updateMatrixWorld(true);
  }

  /** Renderiza un fotograma y lo deja en `pixels` (RGBA, fila 0 abajo como devuelve WebGL). */
  capture(renderer: THREE.WebGLRenderer, scene: THREE.Scene) {
    const prev = renderer.getRenderTarget();
    renderer.setRenderTarget(this.ideal);
    renderer.render(scene, this.cam);
    (this.quad.material as THREE.ShaderMaterial).uniforms.seed.value = (this.frame++ % 1000) * 1.618;
    renderer.setRenderTarget(this.out);
    renderer.render(this.quadScene, this.quadCam);
    renderer.readRenderTargetPixels(this.out, 0, 0, this.m.width, this.m.height, this.pixels);
    renderer.setRenderTarget(prev);
  }

  /** RGB de 8 bits con la fila 0 arriba (convención de sensor_msgs/Image). */
  rgb(): Uint8Array {
    const { width: w, height: h } = this.m;
    const out = new Uint8Array(w * h * 3);
    for (let y = 0; y < h; y++)
      for (let x = 0; x < w; x++) {
        const s = ((h - 1 - y) * w + x) * 4;
        const d = (y * w + x) * 3;
        out[d] = this.pixels[s];
        out[d + 1] = this.pixels[s + 1];
        out[d + 2] = this.pixels[s + 2];
      }
    return out;
  }

}

/** Pinta píxeles RGBA de WebGL (fila 0 abajo) en un canvas 2D (vista previa). */
export function drawPixels(ctx: CanvasRenderingContext2D, w: number, h: number, pixels: Uint8Array) {
  const img = ctx.createImageData(w, h);
  for (let y = 0; y < h; y++) img.data.set(pixels.subarray((h - 1 - y) * w * 4, (h - y) * w * 4), y * w * 4);
  ctx.putImageData(img, 0, 0);
}
