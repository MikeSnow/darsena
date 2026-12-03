// Escenarios declarativos (hito 10): una prueba completa descrita en JSON (escena, semilla, aleatorización,
// fallos, controlador, duración y criterio de éxito) que se ejecuta sin interfaz y sin ROS. Viven en escenarios/
// y los ejecuta `npm run escenario` y también `npm test` (y por tanto la comprobación diaria de Atalaya).
//
// {
//   "nombre": "acople en la mesa con la válvula 5 atascada",
//   "escena": "mesa_rpo", "semilla": 3, "aleatorizar": false,
//   "controlador": "acople",                    // guiado de src/control/acople.ts (o "ninguno")
//   "mandos": [{ "t": 0, "valvulas": 12 }],     // órdenes fijas en el tiempo (si no hay controlador)
//   "fallos": ["en 4 valvula 5 abierta"],
//   "duracion": 60,
//   "exito": { "acoplado": true, "tMax": 40 }    // o { "posicion": { "cuerpo": "robot", "cerca": [x, y], "radio": 0.2 } }
// }
import { aleatorizar, RANGOS } from '../core/aleatorizacion';
import { Rng } from '../core/rng';
import { SimRunner } from '../core/runner';
import { GuiadoAcople, HZ_GUIADO } from './acople';
import { aV2, type EscenarioV2 } from '../escenarios/escenario';
import { ControlCubesat } from './cubesat';
import { GuiadoCaptura } from './captura';
import { GuiadoInspeccion } from './inspeccion';
import { norma, res } from '../core/espacio/vec';

export interface Escenario {
  nombre: string;
  escena: string;
  semilla?: number;
  aleatorizar?: boolean;
  controlador?: 'acople' | 'ninguno';
  /** Órdenes en el tiempo: válvulas (máscara), rueda (N·m) o velocidad (v, w) de un vehículo. */
  mandos?: { t: number; valvulas?: number; rueda?: number; v?: [number, number, number]; w?: number }[];
  fallos?: string[];
  duracion: number;
  exito: Exito;
}

export type Exito =
  | { acoplado: true; tMax?: number }
  | { posicion: { cuerpo: string; cerca: [number, number] | [number, number, number]; radio: number } }
  | { huella: string }
  /** Que el modelo se quede quieto (ni se cae ni «explota»): velocidades < 0,05 al final y nada no finito. */
  | { quieto: true }
  /** Que el giro del CubeSat acabe por debajo de giroMax [°/s] (detumbling). */
  | { giroMax: number }
  /** Inspección: una vuelta completa alrededor del objetivo, sin acercarse más de dMin y apuntándole (±10°). */
  | { inspeccion: { dMin: number; apuntado: number } }
  /** Que el dron pase por todos los puntos de paso (a menos de `tolerancia` [m], 0,5 s seguidos). */
  | { puntosDePaso: { tolerancia: number } }
  /** Que haya al menos n cuerpos en una zona vigilada del escenario (p. ej. las piezas en su caja). */
  | { enZona: { zona: string; n: number } }
  /** Que el brazo capture al cliente y el momento angular del conjunto se conserve (error relativo máximo). */
  | { captura: { momentoMax: number } }
  /** Que la normal de los paneles (+z del CubeSat) acabe apuntando al Sol con un error menor que errorMax [°]. */
  | { apuntadoSol: { errorMax: number } };

export interface ResultadoEscenario {
  nombre: string;
  ok: boolean;
  motivo: string;
  t: number;
  huella: string;
}

/** Ejecuta un escenario v1 (hito 10) o v2 (hito 14) sin interfaz y sin ROS y evalúa su criterio de éxito. */
export async function correrEscenario(entrada: Escenario | EscenarioV2): Promise<ResultadoEscenario> {
  const e = aV2(entrada);
  const semilla = e.semilla ?? 1;
  const r = await SimRunner.create(e, semilla);
  if (e.aleatorizar) {
    const base = r.construida.base;
    if (!base || !RANGOS[base]) throw new Error(`${e.nombre}: solo se aleatorizan las escenas con rangos (${Object.keys(RANGOS).join(', ')})`);
    aleatorizar(r, new Rng(semilla).fork('mundo'), RANGOS[base]);
  }
  for (const f of e.fallos ?? []) {
    const error = r.inyectarFallo(f);
    if (error) throw new Error(`${e.nombre}: ${error}`);
  }
  const s = r.sim;
  // un guiado por caza (dos en orbita_dos)
  const guiados = e.controlador === 'acople' ? r.labs.map((l) => new GuiadoAcople(l.prefijo)) : [];
  // CubeSat: software de vuelo a 1 Hz con las medidas de sus sensores (giróscopo, magnetómetro, sensor solar)
  const cubesat = (e.controlador === 'cubesat' || e.controlador === 'cubesat-sol') && r.cubesat ? new ControlCubesat(e.controlador === 'cubesat-sol') : null;
  const cadaCubesat = Math.max(1, Math.round(1 / s.dt));
  // servicio en órbita: guiado de captura a 50 Hz y vigilancia del momento angular en cada paso
  const captura = e.controlador === 'captura' && r.servicio ? new GuiadoCaptura() : null;
  const cadaCaptura = Math.max(1, Math.round(0.02 / s.dt));
  const inspeccion = e.controlador === 'inspeccion' && r.lab ? new GuiadoInspeccion() : null;
  const L0 = r.servicio?.momento().L;
  // dron: va al siguiente punto de paso cuando lleva 0,5 s a menos de la tolerancia del actual
  const puntos = e.controlador === 'puntos' && r.dron ? (e.puntosDePaso ?? []) : [];
  const tolPuntos = e.exito && 'puntosDePaso' in e.exito ? e.exito.puntosDePaso.tolerancia : 0.1;
  let punto = 0;
  let dentroDesde = -1;
  const tiemposPuntos: number[] = [];
  if (puntos.length) r.dron!.objetivo = { p: [...puntos[0].p], yaw: puntos[0].yaw ?? 0 };
  let errL = 0;
  const cada = Math.max(1, Math.round(1 / HZ_GUIADO / s.dt));
  const mandos = [...(e.mandos ?? [])].sort((a, b) => a.t - b.t);
  const duracion = e.duracion ?? 5;
  const pasos = Math.round(duracion / s.dt);
  let tAcople = -1;
  for (let k = 0; k < pasos; k++) {
    while (mandos.length && mandos[0].t <= s.time + 1e-9) {
      const m = mandos.shift()!;
      if (m.valvulas !== undefined) r.lab?.ordenar(m.valvulas, false);
      if (m.rueda !== undefined && r.lab) r.lab.rueda = m.rueda;
      if (m.v || m.w !== undefined) r.setCommand({ v: m.v ?? [0, 0, 0], w: m.w ?? 0 });
    }
    if (k % cada === 0) for (const g of guiados) g.paso(r);
    if (captura && k % cadaCaptura === 0) captura.paso(r.servicio!);
    if (inspeccion && k % cadaCubesat === 0) inspeccion.paso(r);
    if (punto < puntos.length) {
      const d = Math.hypot(...r.dron!.posicion.map((x, i) => x - puntos[punto].p[i]));
      if (d < tolPuntos) {
        if (dentroDesde < 0) dentroDesde = s.time;
        if (s.time - dentroDesde >= 0.5) {
          tiemposPuntos.push(dentroDesde);
          punto++;
          dentroDesde = -1;
          if (punto < puntos.length) r.dron!.objetivo = { p: [...puntos[punto].p], yaw: puntos[punto].yaw ?? 0 };
        }
      } else dentroDesde = -1;
    }
    if (r.servicio && L0 && k % 10 === 0) errL = Math.max(errL, norma(res(r.servicio.momento().L, L0)) / norma(L0));
    if (cubesat && k % cadaCubesat === 0) {
      const imu = r.ultimasCubesat.get('imu');
      const mag = r.ultimasCubesat.get('mag');
      const sol = r.ultimasCubesat.get('sol');
      if (imu?.tipo === 'imu' && mag?.tipo === 'mag') {
        // la medida del Sol vale si es de este segundo (si no, el sensor no lo ve: eclipse o fuera de campo)
        const solVale = sol?.tipo === 'sol' && sol.s && s.time - sol.stamp < 0.15 ? sol.s : null;
        const grueso = r.ultimasCubesat.get('sol_grueso');
        const u = cubesat.paso({ w: imu.gyro, b: mag.b, sol: solVale, solGrueso: grueso?.tipo === 'sol_grueso' ? grueso.s : null, ref: r.cubesat!.referencias });
        r.cubesat!.magnetopar = u.magnetopar;
        r.cubesat!.ruedas = u.ruedas;
      }
    }
    r.step(1);
    // acoplado: todos los cazas de la escena
    if (r.labs.length && r.labs.every((l) => l.acoplado) && tAcople < 0) {
      tAcople = s.time;
      if (e.exito && 'acoplado' in e.exito) break;
    }
  }
  const huella = s.hash();
  const t = s.time;
  let ok = false;
  let motivo = '';
  const x = e.exito;
  if (!x) {
    // sin criterio: que corra sin errores y sin valores no finitos
    ok = Array.from(s.qpos).every(Number.isFinite) && Array.from(s.qvel).every(Number.isFinite);
    motivo = ok ? `corre ${t.toFixed(1)} s sin valores no finitos` : 'valores no finitos en el estado';
  } else if ('acoplado' in x) {
    ok = tAcople >= 0 && (x.tMax === undefined || tAcople <= x.tMax);
    motivo = tAcople >= 0 ? `acopla en ${tAcople.toFixed(1)} s${x.tMax !== undefined ? ` (máx. ${x.tMax} s)` : ''}` : `sin acoplar en ${duracion} s`;
  } else if ('posicion' in x) {
    const p = s.bodyPose(x.posicion.cuerpo).p;
    const d = Math.hypot(...x.posicion.cerca.map((c, i) => p[i] - c));
    ok = d <= x.posicion.radio;
    motivo = `${x.posicion.cuerpo} a ${d.toFixed(3)} m de ${JSON.stringify(x.posicion.cerca)} (radio ${x.posicion.radio})`;
  } else if ('inspeccion' in x) {
    const g = inspeccion!;
    const vuelta = (Math.abs(g.recorrido) * 180) / Math.PI;
    const apuntado = g.medidas ? g.apuntadas / g.medidas : 0;
    ok = vuelta >= 360 && g.dMin >= x.inspeccion.dMin && apuntado >= x.inspeccion.apuntado;
    motivo = `${vuelta.toFixed(0)}° alrededor del objetivo, a ${g.dMin.toFixed(2)}–${g.dMax.toFixed(2)} m, apuntándole el ${(apuntado * 100).toFixed(0)} % del tiempo; Δv ${r.lab!.impulsos * 1000 < 10 ? (r.lab!.impulsos * 1000).toFixed(2) + ' mm/s' : r.lab!.impulsos.toFixed(3) + ' m/s'}`;
  } else if ('puntosDePaso' in x) {
    ok = puntos.length > 0 && punto === puntos.length;
    motivo = `${punto} de ${puntos.length} puntos de paso a menos de ${x.puntosDePaso.tolerancia * 100} cm${tiemposPuntos.length ? ` (en ${tiemposPuntos.map((t) => t.toFixed(1)).join(', ')} s)` : ''}`;
  } else if ('enZona' in x) {
    const n = r.enZona(x.enZona.zona);
    ok = n >= x.enZona.n;
    motivo = `${n} en la zona «${x.enZona.zona}» (mín. ${x.enZona.n})`;
  } else if ('captura' in x) {
    const l = r.servicio;
    ok = !!l?.capturado && errL < x.captura.momentoMax;
    motivo = `${l?.capturado ? `capturado en t = ${l.tCaptura.toFixed(1)} s` : `sin capturar (${captura?.motivo || captura?.fase})`}; momento angular conservado al ${(errL * 100).toFixed(4)} % (máx. ${x.captura.momentoMax * 100} %)`;
  } else if ('apuntadoSol' in x) {
    const sol = r.cubesat?.solCuerpo;
    const err = sol ? (Math.acos(Math.max(-1, Math.min(1, sol[2]))) * 180) / Math.PI : NaN;
    ok = err < x.apuntadoSol.errorMax && (r.cubesat?.iluminacion ?? 0) > 0.5;
    motivo = `+z a ${err.toFixed(2)}° del Sol (máx. ${x.apuntadoSol.errorMax}°)${(r.cubesat?.iluminacion ?? 0) > 0.5 ? '' : ', en eclipse'}`;
  } else if ('giroMax' in x) {
    const w = r.cubesat ? (Math.hypot(...r.cubesat.omega) * 180) / Math.PI : NaN;
    ok = w < x.giroMax;
    motivo = `giro final ${w.toFixed(3)}°/s (máx. ${x.giroMax}°/s)`;
  } else if ('quieto' in x) {
    const v = Array.from(s.qvel);
    const max = Math.max(0, ...v.map(Math.abs));
    ok = v.every(Number.isFinite) && max < 0.05;
    motivo = `velocidad máxima al final ${max.toExponential(2)}`;
  } else {
    ok = huella === x.huella;
    motivo = `huella ${huella}${ok ? '' : ` (se esperaba ${x.huella})`}`;
  }
  r.dispose();
  return { nombre: e.nombre, ok, motivo, t, huella };
}
