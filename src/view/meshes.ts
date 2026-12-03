// Mallas Three.js a partir de los geoms de MuJoCo (lo usan la vista principal y la cámara del Worker).
import * as THREE from 'three';

export interface GeomInfo {
  type: number;
  size: number[];
  rgba: number[];
  /** No se dibuja (geoms de colisión de los modelos con mallas visuales aparte). */
  oculto?: boolean;
  /** Malla (tipo 7): vértices y caras de MuJoCo. */
  malla?: { v: Float32Array; f: Uint32Array };
}

export function geomMesh(g: GeomInfo): THREE.Mesh | null {
  if (g.oculto) return null;
  const [a, b, c] = g.size;
  let geo: THREE.BufferGeometry;
  switch (g.type) {
    case 0: // plano
      geo = new THREE.PlaneGeometry(2 * (a || 10), 2 * (b || 10));
      break;
    case 2:
      geo = new THREE.SphereGeometry(a, 24, 16);
      break;
    case 3: // cápsula: eje z local
      geo = new THREE.CapsuleGeometry(a, 2 * b, 8, 16).rotateX(Math.PI / 2);
      break;
    case 4:
      geo = new THREE.SphereGeometry(1, 24, 16).scale(a, b, c);
      break;
    case 5:
      geo = new THREE.CylinderGeometry(a, a, 2 * b, 24).rotateX(Math.PI / 2);
      break;
    case 6:
      geo = new THREE.BoxGeometry(2 * a, 2 * b, 2 * c);
      break;
    case 7: // malla (STL/GLB incrustada): vértices y caras tal como los deja MuJoCo
      if (!g.malla) return null;
      geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(g.malla.v, 3));
      geo.setIndex(new THREE.BufferAttribute(g.malla.f, 1));
      geo = geo.toNonIndexed();
      geo.computeVertexNormals();
      break;
    default:
      return null;
  }
  const [r, gg, bb, al] = g.rgba;
  const mat = new THREE.MeshStandardMaterial({ color: new THREE.Color(r, gg, bb), transparent: al < 1, opacity: al, roughness: 0.7 });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.matrixAutoUpdate = false;
  return mesh;
}

/** Escena con las luces de Dársena y una malla por geom (las que no se pueden dibujar quedan vacías). */
export function buildScene(geoms: GeomInfo[]) {
  THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x070d1c);
  const cielo = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 1.1);
  scene.add(cielo);
  const sun = new THREE.DirectionalLight(0xffffff, 1.4);
  sun.position.set(3, -2, 6);
  scene.add(sun);
  const luces = { cielo, sol: sun };
  const meshes = geoms.map((g) => {
    const m = geomMesh(g) ?? new THREE.Mesh();
    m.matrixAutoUpdate = false;
    scene.add(m);
    return m;
  });
  return { scene, meshes, luces };
}

/** Coloca cada malla con las posiciones (xpos) y rotaciones (xmat, fila mayor) de MuJoCo. */
export function placeMeshes(meshes: THREE.Mesh[], xpos: ArrayLike<number>, xmat: ArrayLike<number>) {
  meshes.forEach((mesh, i) => {
    const R = (k: number) => xmat[9 * i + k];
    const p = (k: number) => xpos[3 * i + k];
    mesh.matrix.set(R(0), R(1), R(2), p(0), R(3), R(4), R(5), p(1), R(6), R(7), R(8), p(2), 0, 0, 0, 1);
    mesh.matrixWorldNeedsUpdate = true;
  });
}
