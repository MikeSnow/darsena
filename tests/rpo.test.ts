// Laboratorio RPO: válvulas, rueda de reacción, dinámica de Hill frente a la solución analítica y acople.
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { Rng } from '../src/core/rng';
import { EMPUJE, hillAccel, mesaRpo, N_LEO, orbitaRpo, RpoLab, valvulasPara } from '../src/core/rpo';

/** Solución cerrada de Clohessy-Wiltshire (x radial, y a lo largo de la órbita). */
function cw(x0: number, y0: number, vx0: number, vy0: number, n: number, t: number) {
  const [c, s] = [Math.cos(n * t), Math.sin(n * t)];
  return {
    x: (4 - 3 * c) * x0 + (s / n) * vx0 + (2 / n) * (1 - c) * vy0,
    y: 6 * (s - n * t) * x0 + y0 - (2 / n) * (1 - c) * vx0 + ((4 * s - 3 * n * t) / n) * vy0,
  };
}

const lab = async (modo: 'mesa' | 'orbita') => {
  const sim = await Sim.fromXml(modo === 'mesa' ? mesaRpo() : orbitaRpo());
  return { sim, lab: new RpoLab(sim, new Rng(1), modo) };
};
const correr = (sim: Sim, l: RpoLab, segundos: number, cada?: () => void, salidas?: (s: ReturnType<RpoLab['medir']>) => void) => {
  const n = Math.round(segundos / sim.dt);
  for (let k = 0; k < n; k++) {
    cada?.();
    l.aplicar();
    sim.step();
    salidas?.(l.medir());
  }
};

describe('mesa de aire', () => {
  it('dos válvulas dan a = 2F/m durante 1 s (±3 %)', async () => {
    const { sim, lab: l } = await lab('mesa');
    l.ordenar(valvulasPara(1, 0, 0), false);
    correr(sim, l, 1);
    const v = sim.joint('caza_x').v;
    const esperado = (2 * EMPUJE) / l.masaCaza;
    expect(Math.abs(v - esperado) / esperado).toBeLessThan(0.03);
    sim.dispose();
  });

  it('un par de válvulas opuestas gira el caza sin desplazarlo', async () => {
    const { sim, lab: l } = await lab('mesa');
    l.ordenar(valvulasPara(0, 0, 1), false);
    correr(sim, l, 1);
    expect(sim.joint('caza_th').v).toBeGreaterThan(0.1);
    // la sonda desplaza el centro de masas ~1 mm del eje de giro: un poco de deriva es física
    expect(Math.hypot(sim.joint('caza_x').q, sim.joint('caza_y').q)).toBeLessThan(0.005);
    sim.dispose();
  });

  it('la rueda de reacción gira el caza en sentido contrario', async () => {
    const { sim, lab: l } = await lab('mesa');
    l.rueda = 0.01;
    correr(sim, l, 1);
    expect(sim.sensor('vel_rueda')[0]).toBeGreaterThan(0);
    expect(sim.joint('caza_th').v).toBeLessThan(0);
    sim.dispose();
  });

  it('acopla: la sonda entra en el puerto a 4 cm/s y se publica /acople', async () => {
    const { sim, lab: l } = await lab('mesa');
    // alinear el caza con el puerto (objetivo en (0,15; 0,1), puerto hacia −x) y lanzarlo hacia él
    sim.qpos[sim.joints.get('caza_x')!.qpos] = 0.15 - 0.095 - 0.116 - 0.05 + 0.18;
    sim.qpos[sim.joints.get('caza_y')!.qpos] = 0.1 + 0.12;
    sim.forward();
    const salidas: string[] = [];
    let empujando = true;
    correr(sim, l, 4, () => {
      if (empujando && sim.joint('caza_x').v >= 0.04) {
        empujando = false;
        l.ordenar(0, false);
      } else if (empujando) l.ordenar(valvulasPara(1, 0, 0), false);
    }, (out) => out.forEach((s) => s.tipo === 'acople' && s.acoplado && salidas.push(s.topic)));
    expect(salidas).toContain('/acople');
    sim.dispose();
  });
});

describe('órbita (Hill)', () => {
  it('la aceleración de Hill es la de Clohessy-Wiltshire', () => {
    const a = hillAccel([10, 0, 5], [0, 1, 0], 0.001);
    expect(a[0]).toBeCloseTo(3e-6 * 10 + 2e-3, 12);
    expect(a[1]).toBeCloseTo(0, 12);
    expect(a[2]).toBeCloseTo(-1e-6 * 5, 12);
  });

  it('deriva libre durante media órbita igual a la solución cerrada (< 5 cm tras recorrer cientos de metros)', async () => {
    const { sim, lab: l } = await lab('orbita');
    const n = N_LEO;
    // estado inicial: 20 m por encima (radial) y 3 m por detrás, sin el ajuste de deriva → se aleja en V-bar
    const j = sim.joints.get('caza')!;
    sim.qpos[j.qpos] = 20;
    sim.qpos[j.qpos + 1] = -3;
    sim.qvel[j.dof + 1] = -1.5 * n * 20 * 0.5;
    sim.forward();
    const T = Math.PI / n;
    const x0 = sim.data.xipos[3 * sim.bodies.get('caza')!];
    const y0 = sim.data.xipos[3 * sim.bodies.get('caza')! + 1];
    correr(sim, l, T);
    const fin = cw(x0, y0, 0, -1.5 * n * 20 * 0.5, n, sim.time);
    const xi = sim.data.xipos as Float64Array;
    const c = sim.bodies.get('caza')!;
    // la fuerza de Hill se evalúa una vez por paso (no en cada etapa de RK4): error de primer orden, ~0,01 % del recorrido
    expect(Math.hypot(xi[3 * c] - fin.x, xi[3 * c + 1] - fin.y)).toBeLessThan(0.05);
    expect(Math.abs(fin.y - y0)).toBeGreaterThan(10); // de verdad se ha movido
    sim.dispose();
  });
});
