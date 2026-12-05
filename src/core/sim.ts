// Núcleo de simulación: MuJoCo (WebAssembly) con paso fijo, acceso por nombre y estado reproducible.
import loadMujoco from '@mujoco/mujoco';

type Mujoco = Awaited<ReturnType<typeof loadMujoco>>;
type Model = InstanceType<Mujoco['MjModel']>;
type Data = InstanceType<Mujoco['MjData']>;

/** Caché de modelos compilados (MJB): disco en Node (lectorNode.ts), Cache Storage en el navegador. */
export interface CacheCompilados {
  leer(clave: string): Promise<Uint8Array | null>;
  guardar(clave: string, mjb: Uint8Array): Promise<void>;
}
let cacheCompilados: CacheCompilados | null = null;
export function registrarCacheCompilados(c: CacheCompilados | null) {
  cacheCompilados = c;
}

/** SHA-256 del MJCF, de cada fichero (ruta y bytes) y de la versión de MuJoCo (el formato MJB cambia con ella). */
export async function huellaModelo(xml: string, archivos: Map<string, Uint8Array>, version: string): Promise<string> {
  const enc = new TextEncoder();
  const partes: Uint8Array[] = [enc.encode(version), enc.encode(xml)];
  for (const k of [...archivos.keys()].sort()) partes.push(enc.encode(k), archivos.get(k)!);
  const total = new Uint8Array(partes.reduce((s, p) => s + p.length + 4, 0));
  let o = 0;
  for (const p of partes) {
    new DataView(total.buffer).setUint32(o, p.length, true);
    total.set(p, o + 4);
    o += p.length + 4;
  }
  const h = new Uint8Array(await globalThis.crypto.subtle.digest('SHA-256', total));
  return Array.from(h, (b) => b.toString(16).padStart(2, '0')).join('');
}

let mjPromise: Promise<Mujoco> | null = null;
/** Carpetas del sistema de ficheros de Emscripten usadas para compilar (una por modelo). */
let carpetas = 0;
/** Carga el módulo WASM una sola vez por proceso o Worker. */
export function mujoco(): Promise<Mujoco> {
  return (mjPromise ??= loadMujoco());
}

export interface SensorRef {
  name: string;
  adr: number;
  dim: number;
}

export class Sim {
  readonly sensors = new Map<string, SensorRef>();
  readonly actuators = new Map<string, number>();
  readonly bodies = new Map<string, number>();
  readonly sites = new Map<string, number>();
  readonly geoms = new Map<string, number>();
  /** Articulaciones con nombre: dirección en qpos y en qvel. */
  readonly joints = new Map<string, { qpos: number; dof: number; type: number }>();
  /** Actuador que mueve cada articulación (por nombre de articulación), sea cual sea el nombre del actuador. */
  readonly actuadorDe = new Map<string, string>();

  private constructor(
    readonly mj: Mujoco,
    readonly model: Model,
    readonly data: Data,
  ) {
    const m = model as unknown as Record<string, number>;
    const O = mj.mjtObj;
    const sensorAdr = model.sensor_adr as Int32Array;
    const sensorDim = model.sensor_dim as Int32Array;
    for (let i = 0; i < m.nsensor; i++) {
      const name = mj.mj_id2name(model, O.mjOBJ_SENSOR.value, i);
      if (name) this.sensors.set(name, { name, adr: sensorAdr[i], dim: sensorDim[i] });
    }
    const table: [Map<string, number>, number, number][] = [
      [this.actuators, O.mjOBJ_ACTUATOR.value, m.nu],
      [this.bodies, O.mjOBJ_BODY.value, m.nbody],
      [this.sites, O.mjOBJ_SITE.value, m.nsite],
      [this.geoms, O.mjOBJ_GEOM.value, m.ngeom],
    ];
    const qadr = model.jnt_qposadr as Int32Array;
    const dadr = model.jnt_dofadr as Int32Array;
    const jtype = model.jnt_type as Int32Array;
    for (let i = 0; i < m.njnt; i++) {
      const name = mj.mj_id2name(model, O.mjOBJ_JOINT.value, i);
      if (name) this.joints.set(name, { qpos: qadr[i], dof: dadr[i], type: jtype[i] });
    }
    for (const [map, type, n] of table)
      for (let i = 0; i < n; i++) {
        const name = mj.mj_id2name(model, type, i);
        if (name) map.set(name, i);
      }
    // actuadores de articulación (trntype 0 = joint): articulación → actuador
    const trntype = model.actuator_trntype as Int32Array;
    const trnid = model.actuator_trnid as Int32Array;
    for (const [an, ai] of this.actuators)
      if (trntype[ai] === 0) {
        const jn = mj.mj_id2name(model, O.mjOBJ_JOINT.value, trnid[2 * ai]);
        if (jn && !this.actuadorDe.has(jn)) this.actuadorDe.set(jn, an);
      }
  }

  /**
   * Compila una escena MJCF. `archivos`: ficheros que la escena usa (mallas, texturas, MJCF incluidos o adjuntados
   * con <attach>), por su ruta relativa: van al sistema de ficheros virtual de MuJoCo.
   */
  static async fromXml(xml: string, archivos?: Map<string, Uint8Array>): Promise<Sim> {
    const mj = await mujoco();
    let model: Model | null = null;
    if (archivos?.size) {
      // modelos con ficheros (mallas…): compilar cuesta segundos (envolventes convexas); el MJB compilado se guarda
      // por la huella del MJCF y de sus ficheros (hito 17: el UR5e con cámara arranca en < 2 s). Los ficheros van al
      // sistema de ficheros de Emscripten (FS.writeFile copia en bloque; MjVFS.addBuffer va byte a byte: 6 s para un
      // MJB de 22 MB)
      const clave = cacheCompilados ? await huellaModelo(xml, archivos, String(mj.mj_versionString())) : null;
      const FS = (mj as unknown as { FS: { mkdirTree(p: string): void; writeFile(p: string, d: Uint8Array | string): void; unlink(p: string): void } }).FS;
      const dir = `/darsena_${++carpetas}`;
      const escritos: string[] = [];
      const escribir = (ruta: string, datos: Uint8Array | string) => {
        const p = `${dir}/${ruta}`;
        FS.mkdirTree(p.slice(0, p.lastIndexOf('/')));
        FS.writeFile(p, datos);
        escritos.push(p);
      };
      const vfs = new mj.MjVFS();
      try {
        const mjb = clave ? await cacheCompilados!.leer(clave).catch(() => null) : null;
        if (mjb) {
          escribir('compilado.mjb', mjb);
          model = mj.MjModel.from_binary_path(`${dir}/compilado.mjb`, vfs);
        } else {
          for (const [ruta, datos] of archivos) escribir(ruta, datos);
          escribir('escena.xml', xml);
          model = mj.MjModel.from_xml_path(`${dir}/escena.xml`, vfs);
          if (clave) {
            const buf = new mj.Uint8Buffer(Number(mj.mj_sizeModel(model)));
            try {
              mj.mj_saveModel(model, null, buf);
              await cacheCompilados!.guardar(clave, Uint8Array.from(buf.GetView() as Uint8Array)).catch(() => {});
            } finally {
              buf.delete();
            }
          }
        }
      } finally {
        vfs.delete();
        for (const p of escritos) FS.unlink(p);
      }
    } else model = mj.MjModel.from_xml_string(xml);
    const data = new mj.MjData(model);
    mj.mj_forward(model, data);
    return new Sim(mj, model, data);
  }

  get dt(): number {
    return this.model.opt.timestep;
  }
  get time(): number {
    return this.data.time;
  }
  get nq() {
    return this.model.nq;
  }
  get nv() {
    return this.model.nv;
  }
  get nu() {
    return this.model.nu;
  }
  get qpos(): Float64Array {
    return this.data.qpos as Float64Array;
  }
  get qvel(): Float64Array {
    return this.data.qvel as Float64Array;
  }
  get ctrl(): Float64Array {
    return this.data.ctrl as Float64Array;
  }

  /** Avanza n pasos fijos (el paso del modelo: nunca depende del reloj del navegador). */
  step(n = 1) {
    for (let i = 0; i < n; i++) this.mj.mj_step(this.model, this.data);
  }

  /** Recalcula posiciones, sensores y demás derivados tras cambiar qpos/qvel a mano (no avanza el tiempo). */
  forward() {
    this.mj.mj_forward(this.model, this.data);
  }

  reset() {
    this.mj.mj_resetData(this.model, this.data);
    this.mj.mj_forward(this.model, this.data);
  }

  setCtrl(name: string, v: number) {
    const i = this.actuators.get(name);
    if (i === undefined) throw new Error(`actuador desconocido: ${name}`);
    this.ctrl[i] = v;
  }

  /** Valor verdadero (sin ruido) de un sensor MuJoCo, como copia. */
  sensor(name: string): Float64Array {
    const s = this.sensors.get(name);
    if (!s) throw new Error(`sensor desconocido: ${name}`);
    return (this.data.sensordata as Float64Array).slice(s.adr, s.adr + s.dim);
  }

  /** Posición y orientación (cuaternión w,x,y,z) de un cuerpo en el mundo. */
  bodyPose(name: string): { p: [number, number, number]; q: [number, number, number, number] } {
    const i = this.bodies.get(name);
    if (i === undefined) throw new Error(`cuerpo desconocido: ${name}`);
    const xp = this.data.xpos as Float64Array;
    const xq = this.data.xquat as Float64Array;
    return { p: [xp[3 * i], xp[3 * i + 1], xp[3 * i + 2]], q: [xq[4 * i], xq[4 * i + 1], xq[4 * i + 2], xq[4 * i + 3]] };
  }

  /** Posición y velocidad de una articulación de 1 GDL (bisagra o prismática). */
  joint(name: string): { q: number; v: number } {
    const j = this.joints.get(name);
    if (!j) throw new Error(`articulación desconocida: ${name}`);
    return { q: this.qpos[j.qpos], v: this.qvel[j.dof] };
  }

  /** Posición de un site en el mundo. */
  sitePos(name: string): [number, number, number] {
    const i = this.sites.get(name);
    if (i === undefined) throw new Error(`site desconocido: ${name}`);
    const xp = this.data.site_xpos as Float64Array;
    return [xp[3 * i], xp[3 * i + 1], xp[3 * i + 2]];
  }

  /** Matriz de rotación (fila mayor, 3×3) de un site: columnas = ejes del site en el mundo. */
  siteMat(name: string): Float64Array {
    const i = this.sites.get(name)!;
    return (this.data.site_xmat as Float64Array).slice(9 * i, 9 * i + 9);
  }

  /**
   * Rayo desde p en la dirección unitaria v (marco mundo). Devuelve la distancia al primer geom
   * (−1 si no choca), ignorando el cuerpo `exclude` (el propio robot).
   */
  ray(p: number[], v: number[], exclude = -1): { dist: number; geom: number } {
    const gid = new this.mj.IntBuffer(1);
    try {
      const d = this.mj.mj_ray(this.model, this.data, p, v, [1, 1, 1, 1, 1, 1], true, exclude, gid, null);
      return { dist: d, geom: (gid.GetView() as Int32Array)[0] };
    } finally {
      gid.delete();
    }
  }

  /**
   * Muchos rayos desde el mismo punto p (direcciones unitarias `vecs`, planas: x0 y0 z0 x1 …) en una sola
   * llamada a MuJoCo: mucho más rápido que un mj_ray por haz. Distancias (−1 = sin choque o más allá de `cutoff`).
   */
  /** Nombre de un geom ('' si no tiene). */
  nombreGeom(g: number): string {
    return this.mj.mj_id2name(this.model, this.mj.mjtObj.mjOBJ_GEOM.value, g) ?? '';
  }

  /** Como multiRay, y además el geom que alcanza cada rayo (−1 si ninguno) y la normal de la superficie allí. */
  multiRayGeom(p: number[], vecs: Float64Array, exclude = -1, cutoff = 1e6): { dist: Float64Array; geom: Int32Array; normal: Float64Array } {
    const n = vecs.length / 3;
    const gid = new this.mj.IntBuffer(n);
    const dist = new this.mj.DoubleBuffer(n);
    const nor = new this.mj.DoubleBuffer(3 * n);
    try {
      this.mj.mj_multiRay(this.model, this.data, p, Array.from(vecs), [1, 1, 1, 1, 1, 1], true, exclude, gid, dist, nor, n, cutoff);
      return { dist: Float64Array.from(dist.GetView() as Float64Array), geom: Int32Array.from(gid.GetView() as Int32Array), normal: Float64Array.from(nor.GetView() as Float64Array) };
    } finally {
      gid.delete();
      dist.delete();
      nor.delete();
    }
  }

  /** Reflectividad difusa de un geom (0–1): la luminancia de su color (o del de su material). */
  reflectividad(geom: number): number {
    if (!this.reflectividades) {
      // una vez por modelo (los colores no cambian al simular)
      const m = this.model as unknown as { ngeom: number; geom_rgba: Float32Array; geom_matid: Int32Array; mat_rgba: Float32Array };
      this.reflectividades = new Float32Array(m.ngeom);
      for (let g = 0; g < m.ngeom; g++) {
        const mat = m.geom_matid[g];
        const o = mat >= 0 ? 4 * mat : 4 * g;
        const c = mat >= 0 ? m.mat_rgba : m.geom_rgba;
        this.reflectividades[g] = 0.2126 * c[o] + 0.7152 * c[o + 1] + 0.0722 * c[o + 2];
      }
    }
    return geom >= 0 ? this.reflectividades[geom] : 0;
  }
  private reflectividades: Float32Array | null = null;

  multiRay(p: number[], vecs: Float64Array, exclude = -1, cutoff = 1e6): Float64Array {
    const n = vecs.length / 3;
    const gid = new this.mj.IntBuffer(n);
    const dist = new this.mj.DoubleBuffer(n);
    try {
      this.mj.mj_multiRay(this.model, this.data, p, Array.from(vecs), [1, 1, 1, 1, 1, 1], true, exclude, gid, dist, null, n, cutoff);
      return Float64Array.from(dist.GetView() as Float64Array);
    } finally {
      gid.delete();
      dist.delete();
    }
  }

  /** Contactos activos: geoms, distancia (negativa = penetración) [m], punto y fuerza normal [N]. */
  contactos(conFuerza = false): { g1: number; g2: number; dist: number; pos: number[]; normal: number[]; fuerza: number }[] {
    const d = this.data as unknown as { ncon: number; contact: { get(i: number): { geom1: number; geom2: number; dist: number; pos: ArrayLike<number>; frame: ArrayLike<number>; delete(): void } | undefined; delete?(): void } };
    const out = [];
    const f = conFuerza ? new this.mj.DoubleBuffer(6) : null;
    // `data.contact` es una copia nueva de la lista en cada acceso (y queda en la memoria de WASM hasta borrarla):
    // se toma una vez y se borra al final; en el bucle, con cien contactos, se comía 2 GB en medio minuto
    const lista = d.contact;
    try {
      const n = d.ncon;
      for (let i = 0; i < n; i++) {
        const c = lista.get(i);
        if (!c) continue;
        let fuerza = 0;
        if (f) {
          this.mj.mj_contactForce(this.model, this.data, i, f);
          fuerza = (f.GetView() as Float64Array)[0];
        }
        out.push({ g1: c.geom1, g2: c.geom2, dist: c.dist, pos: Array.from(c.pos), normal: Array.from(c.frame).slice(0, 3), fuerza });
        c.delete();
      }
    } finally {
      f?.delete();
      lista.delete?.();
    }
    return out;
  }

  /** Jacobianos de posición y de rotación de un site (3 × nv cada uno, por filas): mj_jacSite. */
  jacSite(site: string): { jacp: Float64Array; jacr: Float64Array } {
    const nv = (this.model as unknown as { nv: number }).nv;
    const jp = new this.mj.DoubleBuffer(3 * nv);
    const jr = new this.mj.DoubleBuffer(3 * nv);
    try {
      this.mj.mj_jacSite(this.model, this.data, jp, jr, this.sites.get(site)!);
      return { jacp: Float64Array.from(jp.GetView() as Float64Array), jacr: Float64Array.from(jr.GetView() as Float64Array) };
    } finally {
      jp.delete();
      jr.delete();
    }
  }

  /** Estado completo para guardar/restaurar (tiempo, posiciones, velocidades, actuadores, mando). */
  snapshot() {
    return {
      time: this.data.time,
      qpos: Float64Array.from(this.qpos),
      qvel: Float64Array.from(this.qvel),
      act: Float64Array.from(this.data.act as Float64Array),
      ctrl: Float64Array.from(this.ctrl),
      // el solver de contacto arranca de la aceleración anterior: sin ella no se repite bit a bit
      warm: Float64Array.from(this.data.qacc_warmstart as Float64Array),
    };
  }

  restore(s: ReturnType<Sim['snapshot']>) {
    this.data.time = s.time;
    this.qpos.set(s.qpos);
    this.qvel.set(s.qvel);
    (this.data.act as Float64Array).set(s.act);
    this.ctrl.set(s.ctrl);
    (this.data.qacc_warmstart as Float64Array).set(s.warm);
    this.mj.mj_forward(this.model, this.data);
  }

  /** Huella del estado (FNV-1a sobre los bytes): dos ejecuciones iguales dan la misma huella. */
  hash(): string {
    let h = 0x811c9dc5;
    for (const arr of [new Float64Array([this.data.time]), this.qpos, this.qvel]) {
      const b = new Uint8Array(arr.buffer.slice(arr.byteOffset, arr.byteOffset + arr.byteLength));
      for (let i = 0; i < b.length; i++) h = Math.imul(h ^ b[i], 0x01000193);
    }
    return (h >>> 0).toString(16).padStart(8, '0');
  }

  dispose() {
    this.data.delete();
    this.model.delete();
  }
}
