// Modo sin interfaz: la misma simulación que el navegador, en Node, conectada a ROS 2 por el puente.
// Útil para trabajar con ROS (Nav2, rosbag, pruebas) sin abrir el navegador, y para la CI.
//   npm run headless -- --escena diferencial --semilla 1 --ws ws://localhost:10000 [--velocidad 1] [--duracion 60]
import { SimRunner, SCENES } from './core/runner';
import { RosBridge } from './ros/bridge';
import { decodeFloat32, decodeJointTrajectory, decodeUInt16, TYPES } from './ros/msgs';

const arg = (name: string, def: string) => {
  const i = process.argv.indexOf(`--${name}`);
  return i > 0 ? process.argv[i + 1] : def;
};
const scene = arg('escena', 'diferencial');
const seed = Number(arg('semilla', '1'));
const url = arg('ws', 'ws://localhost:10000');
const speed = Number(arg('velocidad', '1'));
const duration = Number(arg('duracion', 'Infinity'));
if (!SCENES[scene]) throw new Error(`escena desconocida: ${scene} (hay: ${Object.keys(SCENES).join(', ')})`);

const runner = await SimRunner.create(scene, seed);
const ros = new RosBridge({ url, node: 'darsena' });
await ros.connect();
runner.ros = ros;
await ros.onTwist('/cmd_vel', (t) => runner.setRosCommand({ v: [t.linear[0], t.linear[1], t.linear[2]], w: t.angular[2] }));
await ros.subscribe('/darsena/trayectoria', TYPES.JointTrajectory, (b) => {
  const t = decodeJointTrajectory(b);
  runner.followTrajectory(t.names, t.points);
});
await ros.subscribe('/caza/valvulas', TYPES.UInt16, (b) => runner.setRosValves(decodeUInt16(b)));
await ros.subscribe('/caza/rueda', TYPES.Float32, (b) => {
  if (runner.lab) runner.lab.rueda = decodeFloat32(b);
});
console.log(`Dársena sin interfaz · escena ${scene} · semilla ${seed} · ${url} · ×${speed}`);

// paso fijo al ritmo del reloj de pared × velocidad (con tope para no bloquear el proceso)
const dt = runner.sim.dt;
let wall0 = performance.now();
let sim0 = runner.sim.time;
let lastLog = 0;
const timer = setInterval(() => {
  const want = sim0 + ((performance.now() - wall0) / 1000) * speed;
  const n = Math.min(4000, Math.max(0, Math.round((want - runner.sim.time) / dt)));
  if (n > 3000) {
    // vamos muy atrasados (el proceso estuvo bloqueado): no intentes recuperar, sigue desde aquí
    wall0 = performance.now();
    sim0 = runner.sim.time;
  }
  runner.step(n);
  if (runner.sim.time - lastLog >= 5) {
    lastLog = runner.sim.time;
    const p = runner.sim.bodies.has('robot') ? runner.sim.bodyPose('robot').p : null;
    const st = ros.status();
    const cubo = runner.sim.sensors.has('pos_cubo') ? ` · cubo z = ${runner.sim.sensor('pos_cubo')[2].toFixed(3)} m` : '';
    console.log(`t = ${runner.sim.time.toFixed(1)} s${p ? ` · robot (${p[0].toFixed(2)}, ${p[1].toFixed(2)}, ${p[2].toFixed(2)})` : ''} ${cubo} · enviados ${st.sent} · recibidos ${st.received}${st.pending.length ? ` · sin hash: ${st.pending.map((x) => x.split('::')[3]).join(', ')}` : ''}`);
  }
  if (runner.sim.time >= duration) {
    clearInterval(timer);
    void ros.close().then(() => process.exit(0));
  }
}, 5);
