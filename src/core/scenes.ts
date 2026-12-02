// Escenas MJCF de serie. Convención: z arriba, x adelante; los sites de sensores siguen la convención ROS (x adelante, y izquierda, z arriba).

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
export function diffDriveRoom(dt = 0.002) {
  const wall = (n: string, x: number, y: number, sx: number, sy: number) => `<geom name="${n}" type="box" pos="${x} ${y} 0.25" size="${sx} ${sy} 0.25" rgba="0.6 0.6 0.65 1"/>`;
  return `<mujoco model="diferencial">
  <option timestep="${dt}" integrator="implicitfast"/>
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1"/>
    <geom name="suelo" type="plane" size="5 5 0.1" rgba="0.2 0.22 0.26 1"/>
    ${wall('pared_n', 0, 2.05, 3.1, 0.05)}${wall('pared_s', 0, -2.05, 3.1, 0.05)}${wall('pared_e', 3.05, 0, 0.05, 2)}${wall('pared_o', -3.05, 0, 0.05, 2)}
    <geom name="columna" type="cylinder" pos="1.2 0.8 0.25" size="0.15 0.25" rgba="0.8 0.5 0.2 1"/>
    <body name="robot" pos="0 0 0.06"><freejoint name="base"/>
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
      ${leg('fl', 0.3, 0.15)}${leg('fr', 0.3, -0.15)}${leg('bl', -0.3, 0.15)}${leg('br', -0.3, -0.15)}
    </body>${boxes}
  </worldbody><actuator>${acts}</actuator></mujoco>`;
}
