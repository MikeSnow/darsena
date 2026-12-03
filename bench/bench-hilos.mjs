// Hito 6: MuJoCo de un hilo frente a la versión multihilo (pthreads + SharedArrayBuffer) en una escena pesada.
//   npm run bench:hilos [-- cajas=400 pasos=1000]
// Resultado (dic 2026): el pool de hilos es ~25× más lento en Node y se bloquea en un Worker del navegador.
import loadSt from '@mujoco/mujoco';
import loadMt from '@mujoco/mujoco/mt';
import { medirCajas } from './.banco.mjs';

const NB = Number(process.argv[2] ?? 400);
const N = Number(process.argv[3] ?? 1000);
const ahora = () => performance.now();
console.log(`${NB} cajas, ${N} pasos de 2 ms (Node)`);
const st = await medirCajas(await loadSt(), NB, N, 1, ahora);
console.log(`un hilo                ${st.hz.toFixed(0).padStart(6)} Hz · ${(st.hz * 0.002).toFixed(2)}× · contactos ${st.contactos.toFixed(0)}`);
const mt = await loadMt();
for (const h of [1, 2, 4, 8]) {
  const r = await medirCajas(mt, NB, N, h, ahora, 500);
  console.log(`multihilo, ${h} hilo(s)  ${r.hz.toFixed(0).padStart(6)} Hz · ${(r.hz / st.hz).toFixed(2)}× frente a un hilo`);
}
process.exit(0);
