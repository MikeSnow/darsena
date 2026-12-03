// Lockstep con ROS repetible (hito 6): la misma simulación dos veces, con el controlador de ROS (darsena_lazo,
// en C++) en el lazo, en modo lockstep. Cada periodo de 1 ms Dársena espera su mando; las dos ejecuciones deben
// acabar con la misma huella bit a bit aunque el controlador tarde distinto cada vez.
//   node ejemplos/lockstep/repetir.mjs [segundos=5]   (con el puente y `ros2 run darsena_lazo lazo` en marcha)
import { spawnSync } from 'node:child_process';
import { readFileSync, rmSync } from 'node:fs';

const segundos = process.argv[2] ?? '5';
const huellas = [];
for (const i of [1, 2]) {
  const informe = `bench/.lockstep-${i}.json`;
  rmSync(informe, { force: true });
  const args = ['bench/.headless.mjs', '--escena', 'brazo', '--modo', 'lockstep', '--dt', '0.001', '--js-hz', '1000', '--duracion', segundos, '--informe', informe];
  const t0 = performance.now();
  const r = spawnSync(process.execPath, args, { stdio: ['ignore', 'pipe', 'inherit'], encoding: 'utf8' });
  if (r.status !== 0) {
    console.log(r.stdout);
    console.log(`✗ la ejecución ${i} falló`);
    process.exit(1);
  }
  const d = JSON.parse(readFileSync(informe, 'utf8'));
  const e = d.bucle.esperaControl;
  console.log(`ejecución ${i}: t = ${d.t.toFixed(3)} s en ${((performance.now() - t0) / 1000).toFixed(1)} s de pared · huella ${d.huella} · espera al controlador p50 ${e.p50.toFixed(2)} ms, p99 ${e.p99.toFixed(2)} ms (${e.n} periodos)`);
  huellas.push(d.huella);
}
if (huellas[0] !== huellas[1]) {
  console.log('✗ las huellas no coinciden');
  process.exit(1);
}
console.log('✓ lockstep con ROS repetible bit a bit');
