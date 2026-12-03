// Serialización CDR (XCDR1, little endian) como la usan ROS 2 y rmw_zenoh.
// Cabecera de 4 bytes [0x00, 0x01, 0x00, 0x00]; la alineación cuenta desde después de la cabecera.

export class CdrWriter {
  private buf: Uint8Array;
  private view: DataView;
  private pos = 4;
  constructor(capacity = 256) {
    this.buf = new Uint8Array(capacity);
    this.view = new DataView(this.buf.buffer);
    this.buf.set([0x00, 0x01, 0x00, 0x00]);
  }
  private ensure(n: number) {
    if (this.pos + n <= this.buf.length) return;
    const nb = new Uint8Array(Math.max(this.buf.length * 2, this.pos + n));
    nb.set(this.buf);
    this.buf = nb;
    this.view = new DataView(nb.buffer);
  }
  private align(n: number) {
    const off = (this.pos - 4) % n;
    if (off) {
      this.ensure(n - off);
      this.pos += n - off;
    }
  }
  u8(v: number) {
    this.ensure(1);
    this.view.setUint8(this.pos++, v);
    return this;
  }
  i8(v: number) {
    this.ensure(1);
    this.view.setInt8(this.pos++, v);
    return this;
  }
  u16(v: number) {
    this.align(2);
    this.ensure(2);
    this.view.setUint16(this.pos, v, true);
    this.pos += 2;
    return this;
  }
  i32(v: number) {
    this.align(4);
    this.ensure(4);
    this.view.setInt32(this.pos, v, true);
    this.pos += 4;
    return this;
  }
  u32(v: number) {
    this.align(4);
    this.ensure(4);
    this.view.setUint32(this.pos, v, true);
    this.pos += 4;
    return this;
  }
  f32(v: number) {
    this.align(4);
    this.ensure(4);
    this.view.setFloat32(this.pos, v, true);
    this.pos += 4;
    return this;
  }
  f64(v: number) {
    this.align(8);
    this.ensure(8);
    this.view.setFloat64(this.pos, v, true);
    this.pos += 8;
    return this;
  }
  /** string ROS: uint32 longitud (incluye el NUL) + bytes UTF-8 + NUL. */
  str(s: string) {
    const b = new TextEncoder().encode(s);
    this.u32(b.length + 1);
    this.ensure(b.length + 1);
    this.buf.set(b, this.pos);
    this.pos += b.length;
    this.buf[this.pos++] = 0;
    return this;
  }
  /** Bytes tal cual (cuerpo de un uint8[] cuya longitud ya se ha escrito). */
  raw(b: Uint8Array) {
    this.ensure(b.length);
    this.buf.set(b, this.pos);
    this.pos += b.length;
    return this;
  }
  f64s(xs: ArrayLike<number>) {
    for (let i = 0; i < xs.length; i++) this.f64(xs[i]);
    return this;
  }
  /** Secuencia de float64 (uint32 longitud + elementos). */
  f64seq(xs: ArrayLike<number>) {
    this.u32(xs.length);
    for (let i = 0; i < xs.length; i++) this.f64(xs[i]);
    return this;
  }
  /** Secuencia de strings. */
  strseq(xs: string[]) {
    this.u32(xs.length);
    for (const x of xs) this.str(x);
    return this;
  }
  /** Secuencia de float32 (uint32 longitud + elementos). */
  f32seq(xs: ArrayLike<number>) {
    this.u32(xs.length);
    for (let i = 0; i < xs.length; i++) this.f32(xs[i]);
    return this;
  }
  bytes(): Uint8Array {
    return this.buf.slice(0, this.pos);
  }
}

export class CdrReader {
  private view: DataView;
  private pos = 4;
  constructor(private readonly buf: Uint8Array) {
    this.view = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
    if (buf[1] !== 0x01) throw new Error('solo se admite CDR little endian');
  }
  private align(n: number) {
    const off = (this.pos - 4) % n;
    if (off) this.pos += n - off;
  }
  u8() {
    return this.view.getUint8(this.pos++);
  }
  u32() {
    this.align(4);
    const v = this.view.getUint32(this.pos, true);
    this.pos += 4;
    return v;
  }
  i32() {
    this.align(4);
    const v = this.view.getInt32(this.pos, true);
    this.pos += 4;
    return v;
  }
  f64() {
    this.align(8);
    const v = this.view.getFloat64(this.pos, true);
    this.pos += 8;
    return v;
  }
  f64seq(): number[] {
    const n = this.u32();
    return Array.from({ length: n }, () => this.f64());
  }
  strseq(): string[] {
    const n = this.u32();
    return Array.from({ length: n }, () => this.str());
  }
  str() {
    const n = this.u32();
    const s = new TextDecoder().decode(this.buf.subarray(this.pos, this.pos + n - 1));
    this.pos += n;
    return s;
  }
}
