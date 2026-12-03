// Validador de modelos (hito 12): lo que más hace «explotar» un robot en Gazebo, comprobado y corregido antes de
// simular, con un aviso por cada cosa que se cambia.
//   - masas nulas o negativas;
//   - tensores de inercia que no son físicos: no definidos positivos o sin cumplir la desigualdad triangular
//     (I1 + I2 ≥ I3); MuJoCo ni los compila, y otros motores los integran y divergen;
//   - inercias ridículamente pequeñas para su masa (radio de giro < 1 mm: típicas de URDF con «1e-9» de relleno);
//   - modelos que parecen estar en milímetros (eslabones de decenas de metros);
//   - ejes de inercia cambiados: la geometría es claramente larga en un eje y el momento menor no está en él
//     (típico al exportar de un CAD con otro eje «arriba»); se permutan los momentos para que encajen;
//   - mallas de colisión pesadas (> 5000 caras): se choca con su envolvente convexa simplificada (maxhullvert).
import { CARAS_COLISION_MAX, type Malla } from '../core/mallas';
// Lo que no es físico se sustituye por la inercia de una caja maciza que envuelve las colisiones del eslabón (o, si
// no hay, de una esfera de agua de esa masa): no es exacta, pero es estable y del orden correcto.

export interface Validacion {
  urdf: string;
  avisos: string[];
}

const num = (s: string | undefined, def = 0) => (s === undefined ? def : Number(s));
const atr = (tag: string, nombre: string) => new RegExp(`${nombre}="([^"]*)"`).exec(tag)?.[1];

/** Valores propios de una matriz simétrica 3×3 (Jacobi). */
export function valoresPropios(m: number[][]): number[] {
  const a = m.map((r) => [...r]);
  for (let it = 0; it < 50; it++) {
    let p = 0;
    let q = 1;
    for (const [i, j] of [[0, 1], [0, 2], [1, 2]]) if (Math.abs(a[i][j]) > Math.abs(a[p][q])) [p, q] = [i, j];
    if (Math.abs(a[p][q]) < 1e-15) break;
    const th = 0.5 * Math.atan2(2 * a[p][q], a[q][q] - a[p][p]);
    const [c, s] = [Math.cos(th), Math.sin(th)];
    for (let k = 0; k < 3; k++) {
      const [akp, akq] = [a[k][p], a[k][q]];
      a[k][p] = c * akp - s * akq;
      a[k][q] = s * akp + c * akq;
    }
    for (let k = 0; k < 3; k++) {
      const [apk, aqk] = [a[p][k], a[q][k]];
      a[p][k] = c * apk - s * aqk;
      a[q][k] = s * apk + c * aqk;
    }
  }
  return [a[0][0], a[1][1], a[2][2]].sort((x, y) => x - y);
}

/** Mallas de colisión pesadas de un URDF (las que urdf.ts simplifica): un aviso por malla. */
export function validarMallas(urdf: string, mallas: Record<string, Malla>): string[] {
  const avisos: string[] = [];
  for (const link of urdf.match(/<link\b[\s\S]*?<\/link>/g) ?? []) {
    const nombre = atr(link, 'name');
    for (const c of link.match(/<collision[\s\S]*?<\/collision>/g) ?? []) {
      const ruta = /<mesh[^>]*filename="([^"]+)"/.exec(c)?.[1];
      const m = ruta ? (mallas[ruta] ?? mallas[ruta.split(/[\\/]/).pop()!]) : undefined;
      const caras = m ? m.caras.length / 3 : 0;
      if (caras > CARAS_COLISION_MAX) avisos.push(`${nombre}: malla de colisión ${ruta} con ${caras} caras: se choca con su envolvente convexa de 64 vértices (se dibuja entera)`);
    }
  }
  return avisos;
}

/** Tamaño (x, y, z) de la caja que envuelve las colisiones primitivas de un eslabón, o null. */
function cajaColisiones(link: string): [number, number, number] | null {
  let t: [number, number, number] | null = null;
  const crecer = (d: [number, number, number]) => (t = t ? [Math.max(t[0], d[0]), Math.max(t[1], d[1]), Math.max(t[2], d[2])] : d);
  for (const c of link.match(/<collision[\s\S]*?<\/collision>/g) ?? []) {
    const box = /<box[^>]*size="([^"]+)"/.exec(c);
    const cyl = /<cylinder[^>]*\/?>/.exec(c);
    const sph = /<sphere[^>]*radius="([^"]+)"/.exec(c);
    if (box) crecer(box[1].trim().split(/\s+/).map(Number) as [number, number, number]);
    else if (cyl) {
      const r = num(atr(cyl[0], 'radius'));
      crecer([2 * r, 2 * r, num(atr(cyl[0], 'length'))]);
    } else if (sph) crecer([2 * Number(sph[1]), 2 * Number(sph[1]), 2 * Number(sph[1])]);
  }
  return t;
}

export function validarUrdf(urdf: string): Validacion {
  const avisos: string[] = [];
  // escala: ¿orígenes de articulación de decenas de metros? (URDF exportados en mm)
  const desplazamientos = [...urdf.matchAll(/<joint[\s\S]*?<origin[^>]*xyz="([^"]+)"/g)].map((m) => Math.max(...m[1].trim().split(/\s+/).map((x) => Math.abs(Number(x)))));
  if (desplazamientos.length && Math.max(...desplazamientos) > 20) avisos.push(`las articulaciones están a ${Math.max(...desplazamientos).toFixed(0)} m unas de otras: ¿el modelo está en milímetros? (escala 0.001 en las mallas y los orígenes)`);
  // articulaciones móviles sin límites, sin esfuerzo máximo o sin amortiguamiento: se avisa (urdf.ts pone valores
  // por defecto; en Gazebo, sin <dynamics> y con un esfuerzo enorme, los servos oscilan)
  for (const j of urdf.match(/<joint\b[\s\S]*?<\/joint>/g) ?? []) {
    const tipo = atr(j, 'type');
    if (tipo === 'fixed' || tipo === 'floating' || tipo === 'planar') continue;
    const nombre = atr(j, 'name');
    const lim = /<limit[^>]*\/?>/.exec(j)?.[0];
    if (tipo !== 'continuous' && (!lim || atr(lim, 'lower') === undefined || atr(lim, 'upper') === undefined)) avisos.push(`${nombre}: sin límites de posición`);
    if (!lim || !(num(atr(lim, 'effort')) > 0)) avisos.push(`${nombre}: sin esfuerzo máximo (effort)`);
    if (!/<dynamics[^>]*damping=/.test(j)) avisos.push(`${nombre}: sin amortiguamiento (<dynamics damping>)`);
  }
  const salida = urdf.replace(/<link\b[^>]*?name="([^"]+)"[^>]*?(\/>|>[\s\S]*?<\/link>)/g, (link: string, nombre: string) => {
    if (link.endsWith('/>')) return link; // eslabón vacío (sin masa: MuJoCo lo funde con su padre)
    const ine = /<inertial>([\s\S]*?)<\/inertial>/.exec(link);
    if (!ine) return link;
    const masaTag = /<mass[^>]*\/?>/.exec(ine[1])?.[0] ?? '';
    let masa = num(atr(masaTag, 'value'), 0);
    const iTag = /<inertia[^>]*\/?>/.exec(ine[1])?.[0] ?? '';
    const I = [
      [num(atr(iTag, 'ixx')), num(atr(iTag, 'ixy')), num(atr(iTag, 'ixz'))],
      [num(atr(iTag, 'ixy')), num(atr(iTag, 'iyy')), num(atr(iTag, 'iyz'))],
      [num(atr(iTag, 'ixz')), num(atr(iTag, 'iyz')), num(atr(iTag, 'izz'))],
    ];
    let cambiar = false;
    if (!(masa > 0)) {
      avisos.push(`${nombre}: masa ${masa} kg: se pone 0,01 kg`);
      masa = 0.01;
      cambiar = true;
    }
    const l = valoresPropios(I);
    const minimo = masa * 1e-6; // radio de giro de 1 mm
    if (l[0] <= 0) {
      avisos.push(`${nombre}: inercia no definida positiva (valores propios ${l.map((x) => x.toExponential(2)).join(', ')})`);
      cambiar = true;
    } else if (l[0] + l[1] < l[2] * (1 - 1e-9)) {
      avisos.push(`${nombre}: la inercia no cumple la desigualdad triangular (${l[0].toExponential(2)} + ${l[1].toExponential(2)} < ${l[2].toExponential(2)})`);
      cambiar = true;
    } else if (l[0] < minimo) {
      avisos.push(`${nombre}: inercia demasiado pequeña para ${masa} kg (${l[0].toExponential(2)} kg·m²: radio de giro < 1 mm)`);
      cambiar = true;
    }
    // ejes cambiados: con la inercia diagonal, en el marco del eslabón y una caja de colisión alargada (×2), el
    // momento menor tiene que estar en el eje largo
    const diagonal = Math.abs(I[0][1]) + Math.abs(I[0][2]) + Math.abs(I[1][2]) < 1e-12;
    const sinGiro = !/<origin[^>]*rpy="[^"]*[1-9]/.test(ine[1]);
    const caja = cajaColisiones(link);
    if (!cambiar && diagonal && sinGiro && caja) {
      const orden = [0, 1, 2].sort((a, b) => caja[b] - caja[a]);
      const largo = orden[0];
      const d = [I[0][0], I[1][1], I[2][2]];
      const menor = d.indexOf(Math.min(...d));
      if (caja[largo] > 2 * caja[orden[1]] && menor !== largo && d[menor] < 0.9 * d[largo]) {
        const ejes = 'xyz';
        // los momentos, del menor al mayor, a los ejes de la caja del más largo al más corto
        const nuevo = [0, 0, 0];
        const momentos = [...d].sort((a, b) => a - b);
        orden.forEach((eje, k) => (nuevo[eje] = momentos[k]));
        avisos.push(`${nombre}: ejes de inercia cambiados: la colisión es larga en ${ejes[largo]} pero el momento menor está en ${ejes[menor]}; se permutan (${nuevo.map((v) => v.toExponential(2)).join(', ')} kg·m²)`);
        const iNuevo = `<inertia ixx="${nuevo[0]}" ixy="0" ixz="0" iyy="${nuevo[1]}" iyz="0" izz="${nuevo[2]}"/>`;
        return link.replace(ine[0], ine[0].replace(iTag, iNuevo));
      }
    }
    if (!cambiar) return link;
    // caja maciza que envuelve las colisiones, o esfera de agua de esa masa
    const c = cajaColisiones(link) ?? (() => {
      const r = Math.cbrt((3 * masa) / (4 * Math.PI * 1000));
      return [2 * r, 2 * r, 2 * r] as [number, number, number];
    })();
    const [x, y, z] = c.map((d) => Math.max(d, 0.002));
    const nuevo = [(masa * (y * y + z * z)) / 12, (masa * (x * x + z * z)) / 12, (masa * (x * x + y * y)) / 12];
    avisos.push(`${nombre}: se sustituye por la de una caja de ${x.toFixed(3)} × ${y.toFixed(3)} × ${z.toFixed(3)} m (${nuevo.map((v) => v.toExponential(2)).join(', ')} kg·m²)`);
    const inerciaNueva = `<inertia ixx="${nuevo[0]}" ixy="0" ixz="0" iyy="${nuevo[1]}" iyz="0" izz="${nuevo[2]}"/>`;
    const bloque = ine[0].replace(masaTag || /$^/, `<mass value="${masa}"/>`).replace(iTag || /$^/, inerciaNueva);
    return link.replace(ine[0], iTag ? bloque : bloque.replace('</inertial>', `${inerciaNueva}</inertial>`));
  });
  return { urdf: salida, avisos };
}
