// ZIP sin comprimir (método «store»), para exportar el modelo de MuJoCo con sus mallas en un solo fichero. Basta
// para unos MB y no necesita ninguna biblioteca: cabeceras locales, directorio central y su fin, con el CRC-32.

const TABLA = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    t[n] = c >>> 0;
  }
  return t;
})();

export function crc32(b: Uint8Array): number {
  let c = 0xffffffff;
  for (let i = 0; i < b.length; i++) c = TABLA[(c ^ b[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

/** Un .zip con estos ficheros (ruta → contenido), sin comprimir. */
export function zip(ficheros: [string, Uint8Array | string][]): Uint8Array {
  const enc = new TextEncoder();
  const locales: Uint8Array[] = [];
  const centrales: Uint8Array[] = [];
  let desplazamiento = 0;
  for (const [ruta, contenido] of ficheros) {
    const datos = typeof contenido === 'string' ? enc.encode(contenido) : contenido;
    const nombre = enc.encode(ruta);
    const crc = crc32(datos);
    const local = new Uint8Array(30 + nombre.length);
    const dl = new DataView(local.buffer);
    dl.setUint32(0, 0x04034b50, true);
    dl.setUint16(4, 20, true);
    dl.setUint16(6, 0x0800, true); // nombres en UTF-8
    dl.setUint32(14, crc, true);
    dl.setUint32(18, datos.length, true);
    dl.setUint32(22, datos.length, true);
    dl.setUint16(26, nombre.length, true);
    local.set(nombre, 30);
    const central = new Uint8Array(46 + nombre.length);
    const dc = new DataView(central.buffer);
    dc.setUint32(0, 0x02014b50, true);
    dc.setUint16(4, 20, true);
    dc.setUint16(6, 20, true);
    dc.setUint16(8, 0x0800, true);
    dc.setUint32(16, crc, true);
    dc.setUint32(20, datos.length, true);
    dc.setUint32(24, datos.length, true);
    dc.setUint16(28, nombre.length, true);
    dc.setUint32(42, desplazamiento, true);
    central.set(nombre, 46);
    locales.push(local, datos);
    centrales.push(central);
    desplazamiento += local.length + datos.length;
  }
  const tamCentral = centrales.reduce((a, c) => a + c.length, 0);
  const fin = new Uint8Array(22);
  const df = new DataView(fin.buffer);
  df.setUint32(0, 0x06054b50, true);
  df.setUint16(8, ficheros.length, true);
  df.setUint16(10, ficheros.length, true);
  df.setUint32(12, tamCentral, true);
  df.setUint32(16, desplazamiento, true);
  const out = new Uint8Array(desplazamiento + tamCentral + 22);
  let o = 0;
  for (const x of [...locales, ...centrales, fin]) {
    out.set(x, o);
    o += x.length;
  }
  return out;
}
