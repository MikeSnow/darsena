// Modo sin interfaz: la misma simulación que el navegador, en Node, conectada a ROS 2 por el puente.
// Útil para trabajar con ROS (Nav2, rosbag, pruebas) sin abrir el navegador, y para la CI.
//   npm run headless -- --escena diferencial --semilla 1 --ws ws://localhost:10000
//     [--modo real|lockstep|rapido] [--periodo 0.002] [--velocidad 1] [--duracion 60] [--js-hz 100] [--eco]
//     [--informe fichero.json] [--sin-ros] [--dt 0.001] [--mcap grabacion.mcap] [--parametros parametros.json]
import { readFileSync, writeFileSync } from 'node:fs';
import { aplicar, Parametros } from './gemelo/ajuste';
import './modelos/lectorNode';
import { SimRunner, SCENES } from './core/runner';
import { RosBridge } from './ros/bridge';
import { conectarMandos } from './ros/mandos';
import { Bucle, ModoReloj, plataformaNode } from './tiempo/bucle';
import { MedidorLazo } from './tiempo/lazo';
import { urlPuente } from './ros/url';
import { GrabadorMcap } from './ros/mcap';

const arg = (name: string, def: string) => {
  const i = process.argv.indexOf(`--${name}`);
  return i > 0 ? process.argv[i + 1] : def;
};
const scene = arg('escena', 'diferencial');
const seed = Number(arg('semilla', '1'));
// --ws: URL del puente; por defecto, la que responda (localhost o, si WSL dejó de reenviarlo, la IP de WSL)
const url = process.argv.includes('--ws') ? arg('ws', '') : await urlPuente();
const speed = Number(arg('velocidad', '1'));
const duration = Number(arg('duracion', 'Infinity'));
const modo = arg('modo', 'real') as ModoReloj;
const periodo = Number(arg('periodo', '0'));
const jsHz = Number(arg('js-hz', '100'));
const informe = arg('informe', '');
if (!SCENES[scene] && !scene.startsWith('modelo:')) throw new Error(`escena desconocida: ${scene} (hay: ${Object.keys(SCENES).join(', ')})`);
if (!['real', 'lockstep', 'rapido'].includes(modo)) throw new Error(`modo desconocido: ${modo} (real, lockstep o rapido)`);

const runner = await SimRunner.create(scene, seed);
// --parametros: los ajustados a un robot real con `npm run gemelo` (solo mesa_rpo)
if (process.argv.includes('--parametros')) aplicar(runner, JSON.parse(readFileSync(arg('parametros', ''), 'utf8')) as Parametros);
// --dt: otro paso de física (p. ej. 1 ms para publicar /joint_states a 1 kHz)
if (process.argv.includes('--dt')) runner.sim.model.opt.timestep = Number(arg('dt', '0.002'));
runner.jointStatePeriod = 1 / jsHz;
if (modo === 'lockstep') runner.setLockstep(periodo || 1 / jsHz);

// --sin-ros: sin puente (para medir el bucle o correr campañas sin WSL)
const sinRos = process.argv.includes('--sin-ros');
const ros = new RosBridge({ url, node: 'darsena' });
if (!sinRos) await ros.connect();
// lazo: cada /joint_states publicado espera su /joint_commands (con el mismo sello)
const lazo = new MedidorLazo();
// --mcap: graba todo lo que se publica (para Foxglove o `ros2 bag play`), haya ROS o no
const mcap = process.argv.includes('--mcap') ? new GrabadorMcap() : null;
runner.ros = {
  publish(topic, type, payload, stampNs) {
    if (topic === '/joint_states') lazo.publicado(Number(stampNs) / 1e9, performance.now());
    mcap?.escribir(topic, type, payload, stampNs);
    return sinRos ? Promise.resolve(false) : ros.publish(topic, type, payload, stampNs);
  },
};
if (!sinRos) await conectarMandos(ros, () => runner, (stamp) => lazo.respuesta(stamp, performance.now()));
console.log(`Dársena sin interfaz · escena ${scene} · semilla ${seed} · ${sinRos ? 'sin ROS' : url} · modo ${modo}${modo === 'lockstep' ? ` (periodo ${(periodo || 1 / jsHz) * 1000} ms)` : ''} · ×${speed}`);

// lockstep: si el mando tarda, reenvía la frontera cada segundo; pasada la espera máxima, se rinde
const esperaMax = Number(arg('espera-max', '30')) * 1000;
let reenviada = 0;
let abortar = false;
const esperando = (ms: number) => {
  if (ms < 50) reenviada = 0;
  if (ms - reenviada >= 1000) {
    reenviada = ms;
    const n = runner.reenviarFrontera();
    console.log(`lockstep: ${(ms / 1000).toFixed(1)} s esperando el mando de t = ${runner.sim.time.toFixed(3)} s; reenviados ${n} mensajes`);
  }
  if (ms > esperaMax) {
    console.log(`✗ lockstep: más de ${esperaMax / 1000} s sin mando; se para`);
    abortar = true;
    bucle.detener();
  }
};

let lastLog = 0;
const bucle = new Bucle({ dt: runner.sim.dt, paso: () => runner.step(1), puedeAvanzar: () => runner.puedeAvanzar(), esperando }, plataformaNode(), () => {
  if (runner.sim.time - lastLog < 5) return;
  lastLog = runner.sim.time;
  const e = bucle.estado();
  const p = runner.sim.bodies.has('robot') ? runner.sim.bodyPose('robot').p : null;
  const st = ros.status();
  const cubo = runner.sim.sensors.has('pos_cubo') ? ` · cubo z = ${runner.sim.sensor('pos_cubo')[2].toFixed(3)} m` : '';
  const lz = lazo.resumen();
  console.log(
    `t = ${runner.sim.time.toFixed(1)} s · RTF ${e.rtf.toFixed(3)} · jitter p50 ${e.jitter.p50.toFixed(2)} p99 ${e.jitter.p99.toFixed(2)} máx ${e.jitter.max.toFixed(2)} ms` +
      (lz.respondidos ? ` · lazo ${lz.respondidos}/${lz.enviados}, p99 ${lz.latencia.p99.toFixed(2)} ms` : '') +
      (e.esperandoMando ? ' · esperando mando' : '') +
      `${p ? ` · robot (${p[0].toFixed(2)}, ${p[1].toFixed(2)}, ${p[2].toFixed(2)})` : ''}${cubo} · enviados ${st.sent} · recibidos ${st.received}` +
      `${st.pending.length ? ` · sin hash: ${st.pending.map((x) => x.split('::')[3]).join(', ')}` : ''}`,
  );
});
bucle.modo = modo;
bucle.velocidad = speed;
bucle.eco = process.argv.includes('--eco');

const fin = async () => {
  bucle.detener();
  const e = bucle.estado();
  const r = { escena: scene, semilla: seed, modo, t: runner.sim.time, huella: runner.sim.hash(), bucle: e, lazo: lazo.resumen(), ros: ros.status() };
  console.log(`fin · t = ${r.t.toFixed(3)} s · huella ${r.huella} · jitter total p50 ${e.jitterTotal.p50.toFixed(2)} p99 ${e.jitterTotal.p99.toFixed(2)} máx ${e.jitterTotal.max.toFixed(2)} ms · resincronizaciones ${e.resincronizaciones}`);
  if (informe) writeFileSync(informe, JSON.stringify(r, null, 2));
  if (mcap) {
    writeFileSync(arg('mcap', 'grabacion.mcap'), mcap.cerrar());
    console.log(`MCAP: ${arg('mcap', 'grabacion.mcap')} · ${[...mcap.cuentas].map(([t, n]) => `${t} ${n}`).join(' · ')}${mcap.sinDefinicion.size ? ` · sin definición: ${[...mcap.sinDefinicion].join(', ')}` : ''}`);
  }
  await ros.close();
  process.exit(abortar ? 1 : 0);
};
process.on('SIGINT', () => void fin());
process.on('SIGTERM', () => void fin());
await bucle.correr(() => runner.sim.time < duration);
await fin();
