// Modo espejo en vivo por ROS 2 (hito 17, deuda del hito 11): un gemelo de la mesa que escucha lo mismo que el robot
// (/caza/valvulas, /caza/rueda) y su cámara cenital (/caza/pose_cenital), y publica en /gemelo/… sin pisar nada del
// robot ni publicar /clock:
//   /gemelo/caza/pose_cenital  geometry_msgs/PoseStamped   pose del gemelo (marco mesa)
//   /gemelo/error              std_msgs/Float32             error de posición [m] frente a la última pose medida
//   npm run espejo -- [--parametros bench/gemelo/parametros.json] [--ventana 10]
// El instante de cada orden es el del robot: su /clock si lo publica (Dársena) y, si no, la última pose medida más
// el retardo de la cámara (50 ms).
import { readFileSync } from 'node:fs';
import { RosBridge } from '../ros/bridge';
import { urlPuente } from '../ros/url';
import { TYPES, decodeClock, decodeFloat32, decodePoseStamped, decodeUInt16, encodeFloat32, encodePoseStamped, toTime } from '../ros/msgs';
import { Espejo } from './espejo';
import { CdrReader } from '../ros/cdr';
import type { Parametros } from './ajuste';
import '../modelos/lectorNode';

const arg = (n: string, d: string) => {
  const i = process.argv.indexOf(`--${n}`);
  return i > 0 ? process.argv[i + 1] : d;
};
const params = process.argv.includes('--parametros') ? (JSON.parse(readFileSync(arg('parametros', ''), 'utf8')) as Parametros) : null;
const espejo = await Espejo.crear(params);
// ventanas de 2 s: en lazo cerrado, lo que el ajuste no identifica (el par de giro de las válvulas desiguales) lo
// amplifica el controlador, y a 10 s el error ya no dice cómo de bien predice el gemelo
espejo.ventana = Number(arg('ventana', '2'));
const ros = new RosBridge({ url: process.argv.includes('--ws') ? arg('ws', '') : await urlPuente(), node: 'darsena_gemelo' });
await ros.connect();
const ns = (t: number) => BigInt(Math.round(t * 1e9));
let reloj: number | null = null;
let ultimaPose = 0;
const ahora = () => reloj ?? ultimaPose + 0.05;
const rumbo = (q: ArrayLike<number>) => Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
await ros.subscribe('/clock', TYPES.Clock, (b) => {
  const c = decodeClock(b);
  reloj = c.sec + c.nanosec / 1e9;
});
const leerPose = (b: Uint8Array) => {
  const v = new DataView(b.buffer, b.byteOffset, b.byteLength);
  const m = decodePoseStamped(b);
  return { t: v.getInt32(4, true) + v.getUint32(8, true) / 1e9, m };
};
await ros.subscribe('/objetivo/pose_cenital', TYPES.PoseStamped, (b) => {
  const { t, m } = leerPose(b);
  espejo.objetivo({ t, x: m.p[0], y: m.p[1], th: rumbo(m.q) });
});
// telemetría de actuadores del robot (lo aplicado y cuándo): mejor que las órdenes
let telemetria = false;
await ros.subscribe('/caza/actuadores', TYPES.Vector3Stamped, (b) => {
  const r = new CdrReader(b);
  const t = r.u32() + r.u32() / 1e9;
  r.str();
  const [mascara, par] = [r.f64(), r.f64()];
  if (!telemetria) console.log('telemetría de actuadores del robot: el gemelo la usa en vez de las órdenes');
  telemetria = true;
  espejo.actuadores(t, Math.round(mascara), par);
});
// el acople (contacto con el puerto) no lo reproduce el gemelo: se vuelve a anclar
await ros.subscribe('/acople', TYPES.Bool, (b) => {
  if (b[4] === 1) console.log(`acople en el robot: el gemelo se vuelve a anclar`);
  espejo.evento();
});
await ros.subscribe('/caza/valvulas', TYPES.UInt16, (b) => espejo.orden(ahora(), { mascara: decodeUInt16(b) }));
await ros.subscribe('/caza/rueda', TYPES.Float32, (b) => espejo.orden(ahora(), { rueda: decodeFloat32(b) }));
// la cabecera de PoseStamped lleva el sello de la foto: es el instante del robot al que corresponde la pose
await ros.subscribe('/caza/pose_cenital', TYPES.PoseStamped, (b) => {
  const { t, m } = leerPose(b);
  ultimaPose = t;
  const e = espejo.pose({ t, x: m.p[0], y: m.p[1], th: rumbo(m.q) });
  if (!e) return console.log(`gemelo anclado al robot en t = ${t.toFixed(2)} s`);
  const g = e.gemelo;
  const q = [0, 0, Math.sin(g.th / 2), Math.cos(g.th / 2)];
  void ros.publish('/gemelo/caza/pose_cenital', TYPES.PoseStamped, encodePoseStamped({ stamp: toTime(t), frame: m.frame, p: [g.x, g.y, m.p[2]], q }), ns(t));
  void ros.publish('/gemelo/error', TYPES.Float32, encodeFloat32(e.error), ns(t));
  if (process.argv.includes('--detalle') && espejo.errores.length % 15 === 0) console.log(`t ${t.toFixed(2)} real ${m.p[0].toFixed(3)} ${m.p[1].toFixed(3)} gemelo ${g.x.toFixed(3)} ${g.y.toFixed(3)} error ${(e.error * 100).toFixed(1)} cm, ${espejo.pendientes} órdenes en cola`);
  if (e.enVentana >= espejo.ventana - 1e-6) console.log(`ventana de ${espejo.ventana} s hasta t = ${t.toFixed(1)} s: el gemelo se aparta ${(e.error * 100).toFixed(1)} cm y ${((e.errorRumbo * 180) / Math.PI).toFixed(1)}°`);
});
console.log(`espejo en marcha (${params ? 'parámetros ajustados' : 'nominal'}, ventanas de ${espejo.ventana} s)`);
