// Escenas MJCF de serie. Convención: z arriba, x adelante; los sites de sensores siguen la convención ROS (x adelante, y izquierda, z arriba).
import { parseUrdf, urdfToMjcf } from './urdf';
import type { Malla } from './mallas';

/** Péndulo simple (masa casi puntual) para comprobar la física frente a T = 2π√(L/g). */
export function pendulum(L = 1, dt = 0.0005) {
  return `<mujoco model="pendulo">
  <option timestep="${dt}" integrator="RK4"><flag contact="disable"/></option>
  <worldbody>
    <body name="bola" pos="0 0 2">
      <joint name="giro" type="hinge" axis="0 1 0" damping="0"/>
      <geom type="sphere" pos="0 0 ${-L}" size="0.005" mass="1"/>
    </body>
  </worldbody>
  <sensor><jointpos name="angulo" joint="giro"/></sensor>
</mujoco>`;
}

/** Caja quieta en el suelo con una IMU: para la estadística del ruido (la verdad es conocida: ω = 0, f = +g ẑ). */
export function imuBench(dt = 0.002) {
  return `<mujoco model="banco_imu">
  <option timestep="${dt}"/>
  <worldbody>
    <geom type="plane" size="5 5 0.1"/>
    <body name="caja" pos="0 0 0.05"><freejoint/>
      <geom type="box" size="0.1 0.1 0.05" mass="1"/>
      <site name="imu" pos="0 0 0"/>
    </body>
  </worldbody>
  <sensor><gyro name="giro" site="imu"/><accelerometer name="acel" site="imu"/><framepos name="gps" objtype="site" objname="imu"/></sensor>
</mujoco>`;
}

/**
 * Robot diferencial en una habitación de 6×4 m: dos ruedas motrices, rueda loca, IMU, lidar 2D,
 * cámara y odometría. Base del hito 2 (y del ejemplo de Nav2).
 */
export function diffDriveRoom(dt = 0.002, sensores3d = false) {
  const wall = (n: string, x: number, y: number, sx: number, sy: number) => `<geom name="${n}" type="box" pos="${x} ${y} 0.25" size="${sx} ${sy} 0.25" rgba="0.6 0.6 0.65 1"/>`;
  // escena «diferencial_3d» (hito 9): lidar 3D encima, cámara RGB-D delante y algunos objetos más que ver
  const extras3d = sensores3d
    ? `<geom name="caja_a" type="box" pos="2 -1.2 0.2" size="0.2 0.3 0.2" rgba="0.3 0.7 0.4 1"/>
    <geom name="caja_b" type="box" pos="-1.5 1.1 0.15" size="0.25 0.15 0.15" euler="0 0 30" rgba="0.8 0.3 0.3 1"/>
    <geom name="persona" type="capsule" fromto="1.8 0.3 0.1 1.8 0.3 1.5" size="0.18" rgba="0.9 0.8 0.6 1"/>
    <geom name="rampa" type="box" pos="-1.8 -1.2 0.05" size="0.5 0.4 0.05" euler="0 8 0" rgba="0.5 0.5 0.8 1"/>`
    : '';
  const sensores = sensores3d
    ? `<site name="lidar3d" pos="0 0 0.14"/>
      <geom name="soporte_lidar3d" type="cylinder" pos="0 0 0.1" size="0.04 0.03" mass="0.3" rgba="0.15 0.15 0.15 1"/>
      <site name="rgbd" pos="0.16 0 0.05"/>`
    : '';
  return `<mujoco model="${sensores3d ? 'diferencial_3d' : 'diferencial'}">
  <option timestep="${dt}" integrator="implicitfast"/>
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1"/>
    <geom name="suelo" type="plane" size="5 5 0.1" rgba="0.2 0.22 0.26 1"/>
    ${wall('pared_n', 0, 2.05, 3.1, 0.05)}${wall('pared_s', 0, -2.05, 3.1, 0.05)}${wall('pared_e', 3.05, 0, 0.05, 2)}${wall('pared_o', -3.05, 0, 0.05, 2)}
    <geom name="columna" type="cylinder" pos="1.2 0.8 0.25" size="0.15 0.25" rgba="0.8 0.5 0.2 1"/>
    ${extras3d}
    <body name="robot" pos="0 0 0.06"><freejoint name="base"/>
      ${sensores}
      <geom name="chasis" type="box" size="0.15 0.12 0.04" mass="3" rgba="0.2 0.6 0.9 1"/>
      <site name="imu" pos="0 0 0.02"/>
      <site name="lidar" pos="0.05 0 0.07"/>
      <geom name="soporte_lidar" type="cylinder" pos="0.05 0 0.055" size="0.035 0.015" mass="0.1" rgba="0.1 0.1 0.1 1"/>
      <site name="camara" pos="0.15 0 0.03"/>
      <body name="rueda_izq" pos="0 0.14 -0.01"><joint name="eje_izq" type="hinge" axis="0 1 0"/>
        <geom type="cylinder" size="0.05 0.015" euler="90 0 0" mass="0.2" friction="1.2 0.01 0.001" rgba="0.1 0.1 0.1 1"/></body>
      <body name="rueda_der" pos="0 -0.14 -0.01"><joint name="eje_der" type="hinge" axis="0 1 0"/>
        <geom type="cylinder" size="0.05 0.015" euler="90 0 0" mass="0.2" friction="1.2 0.01 0.001" rgba="0.1 0.1 0.1 1"/></body>
      <geom name="loca" type="sphere" pos="-0.12 0 -0.04" size="0.02" mass="0.05" friction="0.01 0.001 0.0001"/>
      <!-- hito 17: tope delante (una bola 2 mm por encima del suelo); sin él, el robot cabeceaba hasta 12° al frenar y
           el lidar 2D (a 13 cm del suelo) veía el suelo como un obstáculo a 1–2 m: Nav2 se atascaba una de cada tres
           veces. Apoyada del todo, con cuatro apoyos las ruedas perderían carga y tracción. -->
      <geom name="tope_delante" type="sphere" pos="0.12 0 -0.038" size="0.02" mass="0.05" friction="0.01 0.001 0.0001"/>
    </body>
    <site name="marca_1" pos="3.0 0.5 0.3" size="0.03" rgba="0 1 0 1"/>
    <site name="marca_2" pos="3.0 -0.5 0.3" size="0.03" rgba="0 1 0 1"/>
  </worldbody>
  <actuator>
    <velocity name="motor_izq" joint="eje_izq" kv="2" ctrlrange="-20 20"/>
    <velocity name="motor_der" joint="eje_der" kv="2" ctrlrange="-20 20"/>
  </actuator>
  <sensor>
    <gyro name="giro" site="imu"/><accelerometer name="acel" site="imu"/>
    <framepos name="gps" objtype="site" objname="imu"/>
    <jointvel name="vel_izq" joint="eje_izq"/><jointvel name="vel_der" joint="eje_der"/>
  </sensor>
</mujoco>`;
}

/** Paredes de una nave de w×h metros (con un par de obstáculos) para los vehículos. */
function arena(w: number, h: number) {
  const wall = (n: string, x: number, y: number, sx: number, sy: number) => `<geom name="${n}" type="box" pos="${x} ${y} 0.25" size="${sx} ${sy} 0.25" rgba="0.6 0.6 0.65 1"/>`;
  return `${wall('pared_n', 0, h / 2 + 0.05, w / 2 + 0.1, 0.05)}${wall('pared_s', 0, -h / 2 - 0.05, w / 2 + 0.1, 0.05)}${wall('pared_e', w / 2 + 0.05, 0, 0.05, h / 2)}${wall('pared_o', -w / 2 - 0.05, 0, 0.05, h / 2)}
    <geom name="columna" type="cylinder" pos="${w / 5} ${h / 5} 0.25" size="0.2 0.25" rgba="0.8 0.5 0.2 1"/>
    <geom name="caja_fija" type="box" pos="${-w / 5} ${-h / 6} 0.2" size="0.3 0.3 0.2" rgba="0.5 0.7 0.4 1"/>`;
}

/**
 * Coche Ackermann a escala 1:10 (tipo F1TENTH): batalla L = 0,32 m, vía 0,24 m, ruedas de 5 cm.
 * Tracción trasera (velocidad de las ruedas) y dirección delantera (posición de las manguetas).
 */
export const ACKERMANN = { wheelbase: 0.32, track: 0.24, radius: 0.05, maxSteer: 0.45 };
export function ackermannArena(dt = 0.002) {
  const { wheelbase: L, track: T, radius: r } = ACKERMANN;
  const wheel = (n: string, x: number, y: number, steer: boolean) => `
      <body name="${n}" pos="${x} ${y} 0"><inertial pos="0 0 0" mass="0.03" diaginertia="2e-5 2e-5 2e-5"/>${steer ? `<joint name="giro_${n}" type="hinge" axis="0 0 1" range="-0.5 0.5" damping="0.05"/>` : ''}
        <body name="llanta_${n}"><joint name="eje_${n}" type="hinge" axis="0 1 0"/>
          <geom type="cylinder" size="${r} 0.015" euler="90 0 0" mass="0.15" friction="1.5 0.01 0.001" rgba="0.1 0.1 0.1 1"/></body>
      </body>`;
  return `<mujoco model="ackermann">
  <option timestep="${dt}" integrator="implicitfast"/>
  <worldbody>
    <light pos="0 0 5" dir="0 0 -1"/>
    <geom name="suelo" type="plane" size="8 8 0.1" rgba="0.2 0.22 0.26 1"/>
    ${arena(8, 6)}
    <body name="robot" pos="0 0 ${r + 0.01}"><freejoint name="base"/>
      <geom name="chasis" type="box" pos="${L / 2} 0 0.03" size="${L / 2 + 0.06} 0.09 0.025" mass="2.5" rgba="0.9 0.3 0.3 1"/>
      <site name="imu" pos="${L / 2} 0 0.03"/>
      <site name="lidar" pos="${L / 2 + 0.1} 0 0.09"/>
      <geom name="soporte_lidar" type="cylinder" pos="${L / 2 + 0.1} 0 0.07" size="0.035 0.015" mass="0.1" rgba="0.1 0.1 0.1 1"/>
      <site name="camara" pos="${L + 0.05} 0 0.06"/>
      ${wheel('rueda_ti', 0, T / 2, false)}${wheel('rueda_td', 0, -T / 2, false)}${wheel('rueda_di', L, T / 2, true)}${wheel('rueda_dd', L, -T / 2, true)}
    </body>
  </worldbody>
  <actuator>
    <velocity name="motor_ti" joint="eje_rueda_ti" kv="1.5" ctrlrange="-60 60"/>
    <velocity name="motor_td" joint="eje_rueda_td" kv="1.5" ctrlrange="-60 60"/>
    <position name="direccion_i" joint="giro_rueda_di" kp="40" kv="0.8" ctrlrange="-0.5 0.5"/>
    <position name="direccion_d" joint="giro_rueda_dd" kp="40" kv="0.8" ctrlrange="-0.5 0.5"/>
  </actuator>
  <sensor>
    <gyro name="giro" site="imu"/><accelerometer name="acel" site="imu"/>
    <framepos name="gps" objtype="site" objname="imu"/>
    <jointvel name="vel_ti" joint="eje_rueda_ti"/><jointvel name="vel_td" joint="eje_rueda_td"/>
    <jointpos name="ang_di" joint="giro_rueda_di"/><jointpos name="ang_dd" joint="giro_rueda_dd"/>
  </sensor>
</mujoco>`;
}

/**
 * Cuadricóptero en X de 1,2 kg (brazos de 0,17 m): cada motor es un empuje a lo largo de su z más el par de
 * reacción de la hélice (coeficiente km), alternando el sentido de giro.
 */
export const QUAD = { mass: 1.2, arm: 0.17, km: 0.016, maxThrust: 8 };
export function quadArena(dt = 0.002) {
  const { arm, km } = QUAD;
  const d = arm / Math.SQRT2;
  const rotors: [string, number, number, number][] = [
    ['m1', d, -d, 1], // delante derecha, gira en sentido antihorario → par de reacción horario
    ['m2', -d, d, 1],
    ['m3', d, d, -1],
    ['m4', -d, -d, -1],
  ];
  return `<mujoco model="dron">
  <option timestep="${dt}" integrator="implicitfast" density="1.2" viscosity="0"/>
  <worldbody>
    <light pos="0 0 6" dir="0 0 -1"/>
    <geom name="suelo" type="plane" size="10 10 0.1" rgba="0.2 0.22 0.26 1"/>
    ${arena(10, 8)}
    <body name="robot" pos="0 0 0.1"><freejoint name="base"/>
      <geom name="cuerpo" type="box" size="0.08 0.08 0.025" mass="0.8" rgba="0.2 0.5 0.9 1"/>
      <geom type="capsule" fromto="${-d} ${-d} 0 ${d} ${d} 0" size="0.012" mass="0.1" rgba="0.15 0.15 0.15 1"/>
      <geom type="capsule" fromto="${-d} ${d} 0 ${d} ${-d} 0" size="0.012" mass="0.1" rgba="0.15 0.15 0.15 1"/>
      ${rotors.map(([n, x, y]) => `<geom type="cylinder" pos="${x} ${y} 0.02" size="0.06 0.004" mass="0.05" rgba="0.8 0.8 0.85 0.5"/><site name="${n}" pos="${x} ${y} 0.02"/>`).join('')}
      <geom name="patas" type="box" pos="0 0 -0.045" size="0.06 0.06 0.02" mass="0.05" rgba="0.1 0.1 0.1 1"/>
      <site name="imu" pos="0 0 0"/>
      <site name="camara" pos="0.09 0 -0.01" euler="0 20 0"/>
      <site name="lidar" pos="0 0 0.04"/>
    </body>
  </worldbody>
  <actuator>
    ${rotors.map(([n, , , s]) => `<general name="${n}" site="${n}" gear="0 0 1 0 0 ${s * km}" ctrlrange="0 ${QUAD.maxThrust}" ctrllimited="true"/>`).join('\n    ')}
  </actuator>
  <sensor>
    <gyro name="giro" site="imu"/><accelerometer name="acel" site="imu"/>
    <framepos name="gps" objtype="site" objname="imu"/>
    <framequat name="actitud" objtype="site" objname="imu"/>
    <velocimeter name="velocidad" site="imu"/>
  </sensor>
</mujoco>`;
}

/**
 * Brazo de 6 GDL con pinza (cargado desde su URDF) sobre una mesa, con un cubo de 4 cm y 50 g para coger.
 * La mesa mide 0,40 m de alto; la base del brazo está en el origen, sobre la mesa.
 */
export const MESA_Z = 0.4;
export function armTable(urdf: string, dt = 0.002, mallas?: Record<string, Malla>) {
  const r = parseUrdf(urdf);
  const m = urdfToMjcf(r, { basePos: [0, 0, MESA_Z], fingerFriction: '2 0.05 0.002', mallas });
  // sensores de fuerza que el URDF no describe: fuerza/par en la muñeca (entre mano y brida) y tacto en cada dedo
  const conSite = (cuerpo: string, site: string) => {
    const i = m.bodies.indexOf(`<body name="${cuerpo}"`);
    if (i < 0) return;
    const fin = m.bodies.indexOf('>', i) + 1;
    m.bodies = m.bodies.slice(0, fin) + site + m.bodies.slice(fin);
  };
  conSite('mano', '<site name="ft_muneca" pos="0 0 0"/>');
  conSite('dedo_izq', '<site name="tacto_izq" type="box" pos="0 0.006 0.03" size="0.011 0.008 0.031" rgba="0 1 0 0"/>');
  conSite('dedo_der', '<site name="tacto_der" type="box" pos="0 -0.006 0.03" size="0.011 0.008 0.031" rgba="0 1 0 0"/>');
  return `<mujoco model="${r.name}">
  <!-- URDF usa radianes: sin esto MJCF leería los límites de las articulaciones en grados -->
  <compiler angle="radian"/>
  <option timestep="${dt}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  ${m.assets ? `<asset>
    ${m.assets}
  </asset>` : ''}
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1"/>
    <geom name="suelo" type="plane" size="4 4 0.1" rgba="0.2 0.22 0.26 1"/>
    <geom name="mesa" type="box" pos="0.3 0 ${MESA_Z / 2}" size="0.5 0.45 ${MESA_Z / 2}" rgba="0.55 0.42 0.3 1"/>
${m.bodies}
    <body name="cubo" pos="0.45 0 ${MESA_Z + 0.02}"><freejoint/>
      <geom name="cubo" type="box" size="0.02 0.02 0.02" mass="0.05" friction="1.5 0.05 0.002" condim="4" rgba="0.95 0.6 0.1 1"/>
    </body>
    <site name="camara" pos="0.9 0 0.9" euler="0 -0.61 3.1416"/>
  </worldbody>
  <actuator>
    ${m.actuators}
  </actuator>
  <equality>
    ${m.equality}
  </equality>
  <sensor>${m.sensors}<force name="fuerza_muneca" site="ft_muneca"/><torque name="par_muneca" site="ft_muneca"/><touch name="tacto_izq" site="tacto_izq"/><touch name="tacto_der" site="tacto_der"/><framepos name="pos_cubo" objtype="body" objname="cubo"/><framepos name="pos_tcp" objtype="body" objname="pinza_tcp"/></sensor>
</mujoco>`;
}

/** Cuadrúpedo de 13 cuerpos + 6 cajas (prueba de rendimiento con contactos). */
export function quadrupedBench() {
  const leg = (n: string, x: number, y: number) => `
      <body name="${n}1" pos="${x} ${y} 0"><joint name="${n}h" type="hinge" axis="0 0 1" range="-45 45"/>
        <geom type="capsule" fromto="0 0 0 ${x / 2} ${y / 2} 0" size="0.03"/>
        <body name="${n}2" pos="${x / 2} ${y / 2} 0"><joint name="${n}k" type="hinge" axis="${-y} ${x} 0" range="-60 60"/>
          <geom type="capsule" fromto="0 0 0 ${x / 2} ${y / 2} -0.15" size="0.03"/>
          <body name="${n}3" pos="${x / 2} ${y / 2} -0.15"><joint name="${n}a" type="hinge" axis="${-y} ${x} 0" range="-60 60"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.025"/>
          </body></body></body>`;
  const boxes = Array.from({ length: 6 }, (_, i) => `<body name="caja${i}" pos="${1 + (i % 3) * 0.4} ${-0.6 + Math.floor(i / 3) * 1.2} 0.3"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="0.5"/></body>`).join('');
  const acts = ['fl', 'fr', 'bl', 'br'].flatMap((n) => ['h', 'k', 'a'].map((j) => `<motor name="m_${n}${j}" joint="${n}${j}" gear="20" ctrlrange="-1 1"/>`)).join('');
  return `<mujoco model="cuadrupedo">
  <option timestep="0.002" integrator="implicitfast"/>
  <worldbody><geom type="plane" size="10 10 0.1"/>
    <body name="tronco" pos="0 0 0.5"><freejoint/><geom type="box" size="0.3 0.15 0.05" mass="5"/>
      <site name="camara" pos="0.31 0 0.03"/>
      ${leg('fl', 0.3, 0.15)}${leg('fr', 0.3, -0.15)}${leg('bl', -0.3, 0.15)}${leg('br', -0.3, -0.15)}
    </body>${boxes}
  </worldbody><actuator>${acts}</actuator></mujoco>`;
}
