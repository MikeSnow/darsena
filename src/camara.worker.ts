// Worker de la cámara renderizada: Three.js en un OffscreenCanvas, aparte de la física. El render y la lectura
// de píxeles (readPixels espera a la GPU) tardan milisegundos; en el Worker de física retrasaban los pasos
// siguientes (jitter de decenas de ms). Aquí no frenan a nadie: la imagen lleva el sello del instante simulado
// en que se tomó la pose, y llega unos ms de pared después, como en una cámara real.
import * as THREE from 'three';
import { buildScene, GeomInfo, placeMeshes } from './view/meshes';
import { DEFAULT_CAMERA, RenderedCamera } from './view/camera';

export type ACamara =
  | { t: 'escena'; geoms: GeomInfo[] }
  | { t: 'foto'; stamp: number; escena?: number; xpos: Float64Array; xmat: Float64Array; p: number[]; R: Float64Array; luz?: Luz };
/**
 * Luz del Sol en órbita (escena orbita_real): dirección hacia el Sol en el mundo (LVLH) y fracción iluminada
 * (0 en la sombra de la Tierra). Sin atmósfera no hay luz difusa: solo un poco de luz de la Tierra.
 */
export interface Luz {
  sol: number[];
  iluminacion: number;
}
export type DeCamara = { t: 'foto'; stamp: number; escena?: number; width: number; height: number; pixels: Uint8Array; rgb: Uint8Array; ms: number };

let rig: { renderer: THREE.WebGLRenderer; scene: THREE.Scene; meshes: THREE.Mesh[]; rcam: RenderedCamera; luces: ReturnType<typeof buildScene>['luces'] } | null = null;

self.onmessage = (e: MessageEvent<ACamara>) => {
  const m = e.data;
  if (m.t === 'escena') {
    rig?.renderer.dispose();
    const renderer = new THREE.WebGLRenderer({ canvas: new OffscreenCanvas(DEFAULT_CAMERA.width, DEFAULT_CAMERA.height) as unknown as HTMLCanvasElement });
    const built = buildScene(m.geoms);
    rig = { renderer, scene: built.scene, meshes: built.meshes, rcam: new RenderedCamera(DEFAULT_CAMERA), luces: built.luces };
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
};
