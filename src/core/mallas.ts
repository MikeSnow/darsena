// Mallas (hito 10): STL (binario y ASCII) y glTF binario (.glb) a vértices y caras, para incrustarlas en el MJCF
// como malla en línea (<mesh vertex="…" face="…"/>). Así no hace falta el sistema de ficheros de WebAssembly: la
// malla viaja dentro del texto de la escena, igual en el navegador que en Node.
// MuJoCo usa la malla tal cual para dibujar y su envolvente convexa para chocar (como la mayoría de simuladores).

export interface Malla {
  /** x, y, z por vértice [m]. */
  vertices: Float32Array;
  /** Índices de tres en tres (triángulos). */
  caras: Uint32Array;
}

const dec = new TextDecoder();

/** STL binario o ASCII. Los vértices repetidos se funden (en STL cada triángulo trae los suyos). */
export function leerStl(datos: Uint8Array): Malla {
  const dv = new DataView(datos.buffer, datos.byteOffset, datos.byteLength);
  const n = datos.byteLength >= 84 ? dv.getUint32(80, true) : 0;
  const binario = datos.byteLength === 84 + 50 * n;
  const tris: number[] = [];
  if (binario) {
    for (let i = 0; i < n; i++) {
      const o = 84 + 50 * i + 12; // saltar la normal
      for (let k = 0; k < 9; k++) tris.push(dv.getFloat32(o + 4 * k, true));
    }
  } else {
    const texto = dec.decode(datos);
    for (const m of texto.matchAll(/vertex\s+(\S+)\s+(\S+)\s+(\S+)/g)) tris.push(Number(m[1]), Number(m[2]), Number(m[3]));
    if (!tris.length || tris.length % 9) throw new Error('STL no válido');
  }
  return fundir(tris);
}

function fundir(tris: number[]): Malla {
  const indice = new Map<string, number>();
  const v: number[] = [];
  const caras = new Uint32Array(tris.length / 3);
  for (let i = 0; i < tris.length / 3; i++) {
    const clave = `${tris[3 * i]},${tris[3 * i + 1]},${tris[3 * i + 2]}`;
    let j = indice.get(clave);
    if (j === undefined) {
      j = v.length / 3;
      indice.set(clave, j);
      v.push(tris[3 * i], tris[3 * i + 1], tris[3 * i + 2]);
    }
    caras[i] = j;
  }
  return { vertices: new Float32Array(v), caras };
}

/** glTF binario (.glb): todas las primitivas de triángulos de todas las mallas, con la transformación de sus nodos. */
export function leerGlb(datos: Uint8Array): Malla {
  const dv = new DataView(datos.buffer, datos.byteOffset, datos.byteLength);
  if (dv.getUint32(0, true) !== 0x46546c67) throw new Error('no es un glTF binario (.glb)');
  let o = 12;
  let json: Record<string, any> | null = null;
  let bin: Uint8Array | null = null;
  while (o < datos.byteLength) {
    const len = dv.getUint32(o, true);
    const tipo = dv.getUint32(o + 4, true);
    const trozo = datos.subarray(o + 8, o + 8 + len);
    if (tipo === 0x4e4f534a) json = JSON.parse(dec.decode(trozo));
    else if (tipo === 0x004e4942) bin = trozo;
    o += 8 + len;
  }
  if (!json || !bin) throw new Error('glTF sin JSON o sin datos binarios');
  const g = json;
  const leer = (acc: number): { datos: Float32Array | Uint32Array; n: number; comp: number } => {
    const a = g.accessors[acc];
    const bv = g.bufferViews[a.bufferView];
    const off = (bv.byteOffset ?? 0) + (a.byteOffset ?? 0);
    const comp = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4 }[a.type as string] ?? 1;
    const n = a.count * comp;
    const d = new DataView(bin!.buffer, bin!.byteOffset + off);
    const paso = bv.byteStride ?? 0;
    if (a.componentType === 5126) {
      const out = new Float32Array(n);
      for (let i = 0; i < a.count; i++) for (let c = 0; c < comp; c++) out[i * comp + c] = d.getFloat32((paso || 4 * comp) * i + 4 * c, true);
      return { datos: out, n: a.count, comp };
    }
    const tam = { 5121: 1, 5123: 2, 5125: 4 }[a.componentType as number] ?? 4;
    const out = new Uint32Array(n);
    for (let i = 0; i < n; i++) out[i] = tam === 1 ? d.getUint8(i) : tam === 2 ? d.getUint16(2 * i, true) : d.getUint32(4 * i, true);
    return { datos: out, n: a.count, comp };
  };
  const v: number[] = [];
  const f: number[] = [];
  const nodos = (g.nodes ?? []) as Record<string, any>[];
  // matriz de cada nodo (solo traslación, rotación y escala; sin jerarquía profunda: basta para piezas sueltas)
  const matriz = (n: Record<string, any>) => {
    if (n.matrix) return n.matrix as number[];
    const [x, y, z, w] = n.rotation ?? [0, 0, 0, 1];
    const [sx, sy, sz] = n.scale ?? [1, 1, 1];
    const [tx, ty, tz] = n.translation ?? [0, 0, 0];
    return [
      (1 - 2 * (y * y + z * z)) * sx, 2 * (x * y + w * z) * sx, 2 * (x * z - w * y) * sx, 0,
      2 * (x * y - w * z) * sy, (1 - 2 * (x * x + z * z)) * sy, 2 * (y * z + w * x) * sy, 0,
      2 * (x * z + w * y) * sz, 2 * (y * z - w * x) * sz, (1 - 2 * (x * x + y * y)) * sz, 0,
      tx, ty, tz, 1,
    ];
  };
  const usadas = nodos.filter((n) => n.mesh !== undefined);
  const lista = usadas.length ? usadas.map((n) => ({ mesh: n.mesh as number, M: matriz(n) })) : (g.meshes as unknown[]).map((_, i) => ({ mesh: i, M: matriz({}) }));
  for (const { mesh, M } of lista)
    for (const p of g.meshes[mesh].primitives as Record<string, any>[]) {
      if (p.mode !== undefined && p.mode !== 4) continue; // solo triángulos
      const pos = leer(p.attributes.POSITION);
      const base = v.length / 3;
      for (let i = 0; i < pos.n; i++) {
        const [x, y, z] = [pos.datos[3 * i], pos.datos[3 * i + 1], pos.datos[3 * i + 2]];
        v.push(M[0] * x + M[4] * y + M[8] * z + M[12], M[1] * x + M[5] * y + M[9] * z + M[13], M[2] * x + M[6] * y + M[10] * z + M[14]);
      }
      if (p.indices !== undefined) for (const i of leer(p.indices).datos) f.push(base + i);
      else for (let i = 0; i < pos.n; i++) f.push(base + i);
    }
  // glTF es «y arriba»; MuJoCo y ROS, «z arriba»: (x, y, z) → (x, −z, y)
  for (let i = 0; i < v.length; i += 3) [v[i + 1], v[i + 2]] = [-v[i + 2], v[i + 1]];
  return { vertices: new Float32Array(v), caras: new Uint32Array(f) };
}

/** Lee una malla por su extensión (.stl o .glb). */
export function leerMalla(nombre: string, datos: Uint8Array): Malla {
  if (/\.stl$/i.test(nombre)) return leerStl(datos);
  if (/\.glb$/i.test(nombre)) return leerGlb(datos);
  if (/\.obj$/i.test(nombre)) return leerObj(datos);
  throw new Error(`formato de malla no soportado: ${nombre} (STL, OBJ o GLB)`);
}

/** <mesh> de MJCF en línea, con escala. */
/** Caras a partir de las que una malla de colisión se considera pesada (hito 17): se choca con una envolvente simplificada. */
export const CARAS_COLISION_MAX = 5000;

export function mallaMjcf(nombre: string, m: Malla, escala: [number, number, number] = [1, 1, 1]): string {
  const vs: string[] = [];
  for (let i = 0; i < m.vertices.length; i += 3) vs.push(`${+(m.vertices[i] * escala[0]).toFixed(6)} ${+(m.vertices[i + 1] * escala[1]).toFixed(6)} ${+(m.vertices[i + 2] * escala[2]).toFixed(6)}`);
  // malla pesada: MuJoCo la dibuja entera y choca con su envolvente convexa de 64 vértices como mucho
  const hull = m.caras.length / 3 > CARAS_COLISION_MAX ? ' maxhullvert="64"' : '';
  return `<mesh name="${nombre}" vertex="${vs.join(' ')}" face="${Array.from(m.caras).join(' ')}"${hull}/>`;
}

/** STL binario de una malla (para generar piezas de ejemplo y para los tests). */
export function escribirStl(m: Malla): Uint8Array {
  const n = m.caras.length / 3;
  const out = new Uint8Array(84 + 50 * n);
  const dv = new DataView(out.buffer);
  dv.setUint32(80, n, true);
  for (let i = 0; i < n; i++) {
    const o = 84 + 50 * i + 12;
    for (let k = 0; k < 3; k++) for (let c = 0; c < 3; c++) dv.setFloat32(o + 12 * k + 4 * c, m.vertices[3 * m.caras[3 * i + k] + c], true);
  }
  return out;
}

/** Caja de lados (x, y, z) centrada en el origen, como malla (12 triángulos). */
export function cajaMalla(x: number, y: number, z: number): Malla {
  const [a, b, c] = [x / 2, y / 2, z / 2];
  const v = new Float32Array([-a, -b, -c, a, -b, -c, a, b, -c, -a, b, -c, -a, -b, c, a, -b, c, a, b, c, -a, b, c]);
  const caras = new Uint32Array([0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 2, 3, 7, 2, 7, 6, 1, 2, 6, 1, 6, 5, 0, 4, 7, 0, 7, 3]);
  return { vertices: v, caras };
}

/** Cilindro de radio r y longitud l a lo largo de z, centrado, con n lados. */
export function cilindroMalla(r: number, l: number, n = 24): Malla {
  const v: number[] = [];
  for (let i = 0; i < n; i++) {
    const a = (2 * Math.PI * i) / n;
    v.push(r * Math.cos(a), r * Math.sin(a), -l / 2, r * Math.cos(a), r * Math.sin(a), l / 2);
  }
  v.push(0, 0, -l / 2, 0, 0, l / 2);
  const [c0, c1] = [2 * n, 2 * n + 1];
  const f: number[] = [];
  for (let i = 0; i < n; i++) {
    const [a0, a1, b0, b1] = [2 * i, 2 * i + 1, (2 * i + 2) % (2 * n), (2 * i + 3) % (2 * n)];
    f.push(a0, b0, b1, a0, b1, a1, c0, b0, a0, c1, a1, b1);
  }
  return { vertices: new Float32Array(v), caras: new Uint32Array(f) };
}

/**
 * Versión de un URDF con las colisiones primitivas (box, cylinder) cambiadas por mallas STL equivalentes: para
 * probar las mallas con un robot que ya funciona. Devuelve el URDF nuevo y las mallas por nombre de fichero.
 */
export function urdfConMallas(urdf: string, prefijoRuta = 'package://darsena/mallas/'): { urdf: string; mallas: Record<string, Malla>; stl: Record<string, Uint8Array> } {
  const mallas: Record<string, Malla> = {};
  const stl: Record<string, Uint8Array> = {};
  let k = 0;
  const nueva = urdf.replace(/<collision>([\s\S]*?)<\/collision>/g, (bloque) =>
    bloque
      .replace(/<box size="([^"]+)"\s*\/>/, (_, s: string) => {
        const [x, y, z] = s.trim().split(/\s+/).map(Number);
        const nombre = `pieza_${k++}.stl`;
        mallas[nombre] = cajaMalla(x, y, z);
        stl[nombre] = escribirStl(mallas[nombre]);
        return `<mesh filename="${prefijoRuta}${nombre}"/>`;
      })
      .replace(/<cylinder radius="([^"]+)" length="([^"]+)"\s*\/>/, (_, r: string, l: string) => {
        const nombre = `pieza_${k++}.stl`;
        mallas[nombre] = cilindroMalla(Number(r), Number(l));
        stl[nombre] = escribirStl(mallas[nombre]);
        return `<mesh filename="${prefijoRuta}${nombre}"/>`;
      }),
  );
  return { urdf: nueva, mallas, stl };
}

/** OBJ (texto): vértices «v» y caras «f» (polígonos en abanico; índices desde 1, o negativos desde el final). */
export function leerObj(datos: Uint8Array): Malla {
  const v: number[] = [];
  const f: number[] = [];
  for (const linea of new TextDecoder().decode(datos).split(/\r?\n/)) {
    const p = linea.trim().split(/\s+/);
    if (p[0] === 'v') v.push(Number(p[1]), Number(p[2]), Number(p[3]));
    else if (p[0] === 'f') {
      const idx = p.slice(1).map((x) => {
        const i = parseInt(x.split('/')[0], 10);
        return i < 0 ? v.length / 3 + i : i - 1;
      });
      for (let k = 1; k + 1 < idx.length; k++) f.push(idx[0], idx[k], idx[k + 1]);
    }
  }
  if (!v.length || !f.length) throw new Error('OBJ sin vértices o sin caras');
  return { vertices: new Float32Array(v), caras: new Uint32Array(f) };
}
