// Dibujo de las capas de depuración (hito 17): marcos de los cuerpos (ejes x rojo, y verde, z azul, 10 cm), centros
// de masa (esferas; el del conjunto, más grande y blanco), cajas de inercia (alambre) y contactos (punto y flecha
// de la fuerza normal, 1 cm por newton hasta 30 cm).
import * as THREE from 'three';
import type { DatosDepuracion } from '../core/depuracion';

const mat = (R: number[], p: number[]) => new THREE.Matrix4().set(R[0], R[1], R[2], p[0], R[3], R[4], R[5], p[1], R[6], R[7], R[8], p[2], 0, 0, 0, 1);

export class CapasVista {
  private readonly grupo = new THREE.Group();
  private readonly ejes: THREE.AxesHelper[] = [];
  private readonly bolas: THREE.Mesh[] = [];
  private readonly cajas: THREE.LineSegments[] = [];
  private readonly flechas: THREE.ArrowHelper[] = [];
  private readonly total: THREE.Mesh;
  private readonly matBola = new THREE.MeshBasicMaterial({ color: 0xfacc15, depthTest: false });
  private readonly matCaja = new THREE.LineBasicMaterial({ color: 0xa78bfa, depthTest: false, transparent: true, opacity: 0.8 });
  private readonly geoCaja = new THREE.EdgesGeometry(new THREE.BoxGeometry(2, 2, 2));
  private readonly geoBola = new THREE.SphereGeometry(0.012, 10, 8);

  constructor(escena: THREE.Scene) {
    this.total = new THREE.Mesh(new THREE.SphereGeometry(0.025, 14, 10), new THREE.MeshBasicMaterial({ color: 0xffffff, depthTest: false }));
    this.total.renderOrder = 10;
    this.grupo.add(this.total);
    escena.add(this.grupo);
  }

  /** Cuántos elementos de una lista se usan: crea los que falten y oculta los sobrantes. */
  private ajustar<T extends THREE.Object3D>(lista: T[], n: number, crear: () => T) {
    while (lista.length < n) {
      const o = crear();
      o.renderOrder = 10;
      this.grupo.add(o);
      lista.push(o);
    }
    lista.forEach((o, i) => (o.visible = i < n));
  }

  dibujar(d: DatosDepuracion | null) {
    this.grupo.visible = !!d;
    if (!d) return;
    this.ajustar(this.ejes, d.marcos.length, () => {
      const a = new THREE.AxesHelper(0.1);
      (a.material as THREE.LineBasicMaterial).depthTest = false;
      a.matrixAutoUpdate = false;
      return a;
    });
    d.marcos.forEach((m, i) => this.ejes[i].matrix.copy(mat(m.R, m.p)));
    this.ajustar(this.bolas, d.cdm.length, () => new THREE.Mesh(this.geoBola, this.matBola));
    d.cdm.forEach((c, i) => this.bolas[i].position.set(c.p[0], c.p[1], c.p[2]));
    this.total.visible = !!d.total;
    if (d.total) this.total.position.set(d.total.p[0], d.total.p[1], d.total.p[2]);
    this.ajustar(this.cajas, d.inercias.length, () => {
      const c = new THREE.LineSegments(this.geoCaja, this.matCaja);
      c.matrixAutoUpdate = false;
      return c;
    });
    d.inercias.forEach((x, i) => this.cajas[i].matrix.copy(mat(x.R, x.p).multiply(new THREE.Matrix4().makeScale(x.semilados[0], x.semilados[1], x.semilados[2]))));
    this.ajustar(this.flechas, d.contactos.length, () => {
      const f = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.1, 0xf43f5e, 0.02, 0.012);
      (f.line.material as THREE.LineBasicMaterial).depthTest = false;
      (f.cone.material as THREE.MeshBasicMaterial).depthTest = false;
      return f;
    });
    d.contactos.forEach((c, i) => {
      const f = this.flechas[i];
      f.position.set(c.p[0], c.p[1], c.p[2]);
      f.setDirection(new THREE.Vector3(c.n[0], c.n[1], c.n[2]).normalize());
      f.setLength(Math.max(0.03, Math.min(0.3, 0.01 * c.fuerza)), 0.02, 0.012);
    });
  }
}
