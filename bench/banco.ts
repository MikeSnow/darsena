// Escena de banco de pruebas para el rendimiento: N cajas sueltas cayendo en un montón (muchos contactos e
// islas independientes). La usan bench/bench-hilos.mjs (Node).
export function montonDeCajas(n: number, islas = true): string {
  const lado = Math.ceil(Math.sqrt(n));
  const cajas = Array.from({ length: n }, (_, i) => {
    const x = (i % lado) * 0.25 - lado * 0.125;
    const y = Math.floor(i / lado) * 0.25 - lado * 0.125;
    const z = 0.1 + (i % 3) * 0.22;
    return `<body pos="${x.toFixed(3)} ${y.toFixed(3)} ${z.toFixed(3)}"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="0.5"/></body>`;
  }).join('');
  return `<mujoco><option timestep="0.002" integrator="implicitfast">${islas ? '<flag island="enable"/>' : ''}</option>
  <worldbody><geom type="plane" size="20 20 0.1"/>${cajas}</worldbody></mujoco>`;
}

type Mj = {
  MjModel: { from_xml_string(x: string): { delete(): void } };
  MjData: new (m: unknown) => { ncon: number; delete(): void };
  mj_step(m: unknown, d: unknown): void;
  mju_threadpool?(d: unknown, n: number): void;
};

/** Pasos por segundo con `hilos` hilos (1 = sin pool). Espera `arranque` ms tras crear el pool. */
export async function medirCajas(mj: Mj, cajas: number, pasos: number, hilos: number, ahora: () => number, arranque = 300) {
  const model = mj.MjModel.from_xml_string(montonDeCajas(cajas));
  const data = new mj.MjData(model);
  if (hilos > 1) {
    mj.mju_threadpool!(data, hilos);
    await new Promise((r) => setTimeout(r, arranque));
  }
  for (let k = 0; k < 200; k++) mj.mj_step(model, data);
  const t0 = ahora();
  let con = 0;
  for (let k = 0; k < pasos; k++) {
    mj.mj_step(model, data);
    con += data.ncon;
  }
  const ms = ahora() - t0;
  data.delete();
  model.delete();
  return { hz: (pasos / ms) * 1000, contactos: con / pasos };
}
