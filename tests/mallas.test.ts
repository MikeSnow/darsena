// Hito 10: mallas STL y glTF (.glb) incrustadas en el MJCF, y el brazo con sus colisiones como mallas.
import { describe, expect, it } from 'vitest';
import { cajaMalla, escribirStl, leerGlb, leerStl, urdfConMallas } from '../src/core/mallas';
import { SimRunner } from '../src/core/runner';
import { BRAZO_URDF } from '../src/core/robots/brazo';

/** Un .glb mínimo con una malla (posiciones float32 e índices uint16), con «y arriba» como manda glTF. */
function glbDe(v: Float32Array, f: Uint32Array): Uint8Array {
  const pos = new Float32Array(v.length);
  for (let i = 0; i < v.length; i += 3) pos.set([v[i], v[i + 2], -v[i + 1]], i); // z arriba → y arriba
  const idx = Uint16Array.from(f);
  const binLen = pos.byteLength + idx.byteLength + ((4 - (idx.byteLength % 4)) % 4);
  const json = JSON.stringify({
    asset: { version: '2.0' },
    buffers: [{ byteLength: binLen }],
    bufferViews: [
      { buffer: 0, byteOffset: 0, byteLength: pos.byteLength },
      { buffer: 0, byteOffset: pos.byteLength, byteLength: idx.byteLength },
    ],
    accessors: [
      { bufferView: 0, componentType: 5126, count: v.length / 3, type: 'VEC3' },
      { bufferView: 1, componentType: 5123, count: f.length, type: 'SCALAR' },
    ],
    meshes: [{ primitives: [{ attributes: { POSITION: 0 }, indices: 1 }] }],
    nodes: [{ mesh: 0 }],
  });
  let js = new TextEncoder().encode(json);
  const pad = (4 - (js.length % 4)) % 4;
  js = Uint8Array.from([...js, ...new Array(pad).fill(0x20)]);
  const total = 12 + 8 + js.length + 8 + binLen;
  const out = new Uint8Array(total);
  const dv = new DataView(out.buffer);
  dv.setUint32(0, 0x46546c67, true);
  dv.setUint32(4, 2, true);
  dv.setUint32(8, total, true);
  dv.setUint32(12, js.length, true);
  dv.setUint32(16, 0x4e4f534a, true);
  out.set(js, 20);
  const b = 20 + js.length;
  dv.setUint32(b, binLen, true);
  dv.setUint32(b + 4, 0x004e4942, true);
  out.set(new Uint8Array(pos.buffer), b + 8);
  out.set(new Uint8Array(idx.buffer), b + 8 + pos.byteLength);
  return out;
}

describe('mallas', () => {
  it('STL binario de ida y vuelta: 8 vértices (los repetidos se funden) y 12 triángulos', () => {
    const m = leerStl(escribirStl(cajaMalla(0.2, 0.1, 0.05)));
    expect(m.vertices.length / 3).toBe(8);
    expect(m.caras.length / 3).toBe(12);
    const xs = Array.from({ length: 8 }, (_, i) => m.vertices[3 * i]);
    expect(Math.max(...xs) - Math.min(...xs)).toBeCloseTo(0.2, 6);
  });

  it('STL ASCII', () => {
    const txt = `solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid t\n`;
    const m = leerStl(new TextEncoder().encode(txt));
    expect(m.vertices.length / 3).toBe(3);
    expect(Array.from(m.caras)).toEqual([0, 1, 2]);
  });

  it('glTF binario: pasa de «y arriba» a «z arriba»', () => {
    const c = cajaMalla(0.2, 0.1, 0.05);
    const m = leerGlb(glbDe(c.vertices, c.caras));
    expect(m.caras.length).toBe(36);
    const eje = (k: number) => Array.from({ length: m.vertices.length / 3 }, (_, i) => m.vertices[3 * i + k]);
    expect(Math.max(...eje(1)) - Math.min(...eje(1))).toBeCloseTo(0.1, 6);
    expect(Math.max(...eje(2)) - Math.min(...eje(2))).toBeCloseTo(0.05, 6);
  });

  it('el brazo con mallas STL: carga, sigue sus consignas y choca con la mesa', async () => {
    const { mallas } = urdfConMallas(BRAZO_URDF);
    expect(Object.keys(mallas).length).toBeGreaterThan(5);
    const r = await SimRunner.create('brazo_mallas', 1);
    const s = r.sim;
    const tipos = s.model.geom_type as Int32Array;
    expect(Array.from(tipos).filter((t) => t === 7).length).toBe(Object.keys(mallas).length);
    // sigue una consigna
    s.setCtrl('art_1', 0.5);
    r.step(1500);
    expect(s.joint('art_1').q).toBeCloseTo(0.5, 2);
    // bajar el brazo contra la mesa: las mallas chocan y lo paran por encima del tablero
    // hombro a la horizontal y codo hacia abajo: el antebrazo (31 cm) apunta al tablero, 18 cm por debajo del codo
    s.setCtrl('art_2', 1.5);
    s.setCtrl('art_3', 2.2);
    r.step(2000);
    const mesa = s.geoms.get('mesa')!;
    const con = (s.data as unknown as { ncon: number }).ncon;
    const contacto = (s.data as unknown as { contact: { get(i: number): { geom1: number; geom2: number } } }).contact;
    let conMesa = 0;
    for (let i = 0; i < con; i++) {
      const c = contacto.get(i);
      if ((c.geom1 === mesa && tipos[c.geom2] === 7) || (c.geom2 === mesa && tipos[c.geom1] === 7)) conMesa++;
    }
    expect(conMesa).toBeGreaterThan(0);
    const q2 = s.joint('art_2').q;
    const q3 = s.joint('art_3').q;
    expect(Math.max(1.5 - q2, 2.2 - q3)).toBeGreaterThan(0.1); // no llega a su consigna: la mesa lo impide
    r.dispose();
  });
});
