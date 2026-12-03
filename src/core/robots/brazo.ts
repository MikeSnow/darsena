// Brazo de 6 grados de libertad con pinza paralela (diseño propio de Dársena), en URDF.
// Es la única descripción del robot: Dársena la convierte a MJCF y MoveIt la usa tal cual
// (`npm run urdf` la escribe en ejemplos/brazo/brazo.urdf).

const cyl = (name: string, r: number, len: number, mass: number, color: string, z0 = 0) => {
  const ixx = (mass * (3 * r * r + len * len)) / 12;
  const izz = (mass * r * r) / 2;
  return `  <link name="${name}">
    <visual><origin xyz="0 0 ${z0 + len / 2}"/><geometry><cylinder radius="${r}" length="${len}"/></geometry><material name="${name}_m"><color rgba="${color}"/></material></visual>
    <collision><origin xyz="0 0 ${z0 + len / 2}"/><geometry><cylinder radius="${r}" length="${len}"/></geometry></collision>
    <inertial><origin xyz="0 0 ${z0 + len / 2}"/><mass value="${mass}"/><inertia ixx="${ixx.toExponential(4)}" iyy="${ixx.toExponential(4)}" izz="${izz.toExponential(4)}" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>`;
};
const boxLink = (name: string, sx: number, sy: number, sz: number, mass: number, color: string, ox = 0, oy = 0, oz = 0) => {
  const I = (a: number, b: number) => ((mass * (a * a + b * b)) / 12).toExponential(4);
  return `  <link name="${name}">
    <visual><origin xyz="${ox} ${oy} ${oz}"/><geometry><box size="${sx} ${sy} ${sz}"/></geometry><material name="${name}_m"><color rgba="${color}"/></material></visual>
    <collision><origin xyz="${ox} ${oy} ${oz}"/><geometry><box size="${sx} ${sy} ${sz}"/></geometry></collision>
    <inertial><origin xyz="${ox} ${oy} ${oz}"/><mass value="${mass}"/><inertia ixx="${I(sy, sz)}" iyy="${I(sx, sz)}" izz="${I(sx, sy)}" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>`;
};
const rev = (name: string, parent: string, child: string, z: number, axis: string, lim: number, effort: number) =>
  `  <joint name="${name}" type="revolute"><parent link="${parent}"/><child link="${child}"/><origin xyz="0 0 ${z}"/><axis xyz="${axis}"/>` +
  `<limit lower="${-lim}" upper="${lim}" effort="${effort}" velocity="2.0"/><dynamics damping="0.5"/></joint>`;

const AZUL = '0.22 0.55 0.85 1';
const GRIS = '0.75 0.75 0.78 1';
const NEGRO = '0.12 0.12 0.12 1';

/** Longitudes de los eslabones (m): base 0,08 · hombro 0,10 · brazo 0,30 · antebrazo 0,25 · muñeca 0,06 + 0,06 · brida 0,02. */
export const BRAZO_URDF = `<?xml version="1.0"?>
<robot name="darsena_brazo">
${cyl('base_link', 0.07, 0.08, 2.0, NEGRO)}
${cyl('hombro', 0.055, 0.10, 1.2, AZUL)}
${cyl('brazo', 0.045, 0.30, 1.5, GRIS)}
${cyl('antebrazo', 0.04, 0.25, 1.0, AZUL)}
${cyl('muneca_1', 0.035, 0.06, 0.4, GRIS)}
${cyl('muneca_2', 0.035, 0.06, 0.4, AZUL)}
${cyl('brida', 0.035, 0.02, 0.1, NEGRO)}
${boxLink('mano', 0.04, 0.12, 0.03, 0.25, NEGRO, 0, 0, 0.015)}
${boxLink('dedo_izq', 0.02, 0.012, 0.06, 0.04, GRIS, 0, 0.006, 0.03)}
${boxLink('dedo_der', 0.02, 0.012, 0.06, 0.04, GRIS, 0, -0.006, 0.03)}
  <link name="pinza_tcp"/>
${rev('art_1', 'base_link', 'hombro', 0.08, '0 0 1', 3.0, 40)}
${rev('art_2', 'hombro', 'brazo', 0.10, '0 1 0', 2.0, 60)}
${rev('art_3', 'brazo', 'antebrazo', 0.30, '0 1 0', 2.6, 40)}
${rev('art_4', 'antebrazo', 'muneca_1', 0.25, '0 0 1', 3.0, 10)}
${rev('art_5', 'muneca_1', 'muneca_2', 0.06, '0 1 0', 2.0, 10)}
${rev('art_6', 'muneca_2', 'brida', 0.06, '0 0 1', 3.0, 6)}
  <joint name="brida_mano" type="fixed"><parent link="brida"/><child link="mano"/><origin xyz="0 0 0.02"/></joint>
  <joint name="dedo_izq" type="prismatic"><parent link="mano"/><child link="dedo_izq"/><origin xyz="0 0.0 0.03"/><axis xyz="0 1 0"/><limit lower="0" upper="0.045" effort="40" velocity="0.2"/><dynamics damping="2"/></joint>
  <joint name="dedo_der" type="prismatic"><parent link="mano"/><child link="dedo_der"/><origin xyz="0 0.0 0.03"/><axis xyz="0 -1 0"/><limit lower="0" upper="0.045" effort="40" velocity="0.2"/><dynamics damping="2"/><mimic joint="dedo_izq" multiplier="1" offset="0"/></joint>
  <joint name="mano_tcp" type="fixed"><parent link="mano"/><child link="pinza_tcp"/><origin xyz="0 0 0.08"/></joint>
</robot>
`;

/**
 * IK analítica en el plano vertical que contiene el objetivo (x, y, z en el marco de la base): la pinza apunta hacia
 * abajo. art_1 orienta el plano; art_2 y art_3 son un 2R (brazo 0,30 m, antebrazo + muñeca 0,31 m) que lleva la
 * muñeca 0,16 m por encima del punto; art_5 deja la pinza vertical. Devuelve null si no llega.
 */
export function brazoIkVertical(x: number, y: number, z: number): number[] | null {
  const L1 = 0.3;
  const L2 = 0.31;
  const hombro = 0.08 + 0.1;
  const r = Math.hypot(x, y);
  const dx = r;
  const dz = z + 0.16 - hombro;
  const d2 = dx * dx + dz * dz;
  const c3 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (Math.abs(c3) > 1) return null;
  const q3 = Math.acos(c3);
  const q2 = Math.atan2(dx, dz) - Math.atan2(L2 * Math.sin(q3), L1 + L2 * c3);
  const q5 = Math.PI - q2 - q3;
  return [Math.atan2(y, x), q2, q3, 0, q5, 0];
}

/** Articulaciones del brazo (grupo «brazo» de MoveIt) y de la pinza. */
export const BRAZO_JOINTS = ['art_1', 'art_2', 'art_3', 'art_4', 'art_5', 'art_6'];
export const PINZA_JOINTS = ['dedo_izq'];
