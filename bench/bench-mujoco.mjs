// Hito 0: rendimiento y determinismo de MuJoCo WASM con un robot de ~20 cuerpos y contactos.
import loadMujoco from '@mujoco/mujoco';

// Robot cuadrúpedo: tronco + 4 patas de 3 eslabones (13 cuerpos) + 6 cajas sueltas = 20 cuerpos con contactos.
function robotXml() {
  const leg = (n, x, y) => `
      <body name="${n}1" pos="${x} ${y} 0"><joint name="${n}h" type="hinge" axis="0 0 1" range="-45 45"/>
        <geom type="capsule" fromto="0 0 0 ${x / 2} ${y / 2} 0" size="0.03"/>
        <body name="${n}2" pos="${x / 2} ${y / 2} 0"><joint name="${n}k" type="hinge" axis="${-y} ${x} 0" range="-60 60"/>
          <geom type="capsule" fromto="0 0 0 ${x / 2} ${y / 2} -0.15" size="0.03"/>
          <body name="${n}3" pos="${x / 2} ${y / 2} -0.15"><joint name="${n}a" type="hinge" axis="${-y} ${x} 0" range="-60 60"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.025"/>
          </body></body></body>`;
  const boxes = Array.from({ length: 6 }, (_, i) => `<body name="caja${i}" pos="${1 + (i % 3) * 0.4} ${-0.6 + Math.floor(i / 3) * 1.2} 0.3"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="0.5"/></body>`).join('');
  const acts = ['fl', 'fr', 'bl', 'br'].flatMap((n) => ['h', 'k', 'a'].map((j) => `<motor joint="${n}${j}" gear="20" ctrlrange="-1 1"/>`)).join('');
  return `<mujoco model="banco">
  <option timestep="0.002" integrator="implicitfast"/>
  <worldbody><geom type="plane" size="10 10 0.1"/>
    <body name="tronco" pos="0 0 0.5"><freejoint/><geom type="box" size="0.3 0.15 0.05" mass="5"/>
      ${leg('fl', 0.3, 0.15)}${leg('fr', 0.3, -0.15)}${leg('bl', -0.3, 0.15)}${leg('br', -0.3, -0.15)}
    </body>${boxes}
  </worldbody><actuator>${acts}</actuator></mujoco>`;
}

const mujoco = await loadMujoco();
const model = mujoco.MjModel.from_xml_string(robotXml());
const data = new mujoco.MjData(model);
console.log(`cuerpos ${model.nbody - 1} · articulaciones ${model.njnt} · actuadores ${model.nu} · dt ${model.opt.timestep}`);

function run(steps, seedCtrl) {
  mujoco.mj_resetData(model, data);
  const ctrl = data.ctrl;
  let maxCon = 0;
  for (let k = 0; k < steps; k++) {
    const t = k * model.opt.timestep;
    for (let i = 0; i < model.nu; i++) ctrl[i] = Math.sin(seedCtrl * t + i);
    mujoco.mj_step(model, data);
    if (data.ncon > maxCon) maxCon = data.ncon;
  }
  return { qpos: Float64Array.from(data.qpos), maxCon };
}

run(500, 3); // calentamiento
const N = 20000;
const t0 = performance.now();
const a = run(N, 3);
const ms = performance.now() - t0;
const hz = (N / ms) * 1000;
const b = run(N, 3);
const same = a.qpos.every((v, i) => Object.is(v, b.qpos[i]));
console.log(`${N} pasos en ${ms.toFixed(0)} ms → ${hz.toFixed(0)} Hz de física (${(hz * model.opt.timestep).toFixed(1)}× tiempo real) · contactos máx ${a.maxCon}`);
console.log(`determinismo bit a bit entre dos ejecuciones: ${same ? 'SÍ' : 'NO'} · tronco z = ${a.qpos[2].toFixed(4)}`);
data.delete();
model.delete();
