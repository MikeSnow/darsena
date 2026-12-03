# Catálogo de ejemplos realistas (hito 13)

Cada ejemplo tiene su escenario en `escenarios/` (lo corre `npm test`), su parte ROS 2 de un solo comando (`ejemplos\ejecutar.cmd <ejemplo>`, que arranca el puente, Dársena sin interfaz y lo de WSL) y su test. Los modelos de terceros se descargan solos la primera vez (`npm run modelo -- descargar`), fijados a un commit.

## Terrestres

| Ejemplo | Robot y modelo | Qué hace | Interfaz ROS (la del robot real) | Resultado |
|---|---|---|---|---|
| `ur5e-pick` | UR5e + Robotiq 2F-85 (MuJoCo Menagerie, BSD) | Coge 10 piezas de la mesa y las deja en una caja con MoveIt 2 | `ur_moveit_config` sin cambios; `scaled_joint_trajectory_controller` y `robotiq_gripper_controller/gripper_cmd` (ros2_control); `robotiq_85_left_knuckle_joint` | 10 de 10 en ~50 s |
| `turtlebot3` | TurtleBot3 Burger (URDF oficial, Apache 2.0) con lidar LDS-01 | Nav2 + SLAM en un almacén con estanterías, hasta el otro lado | `/cmd_vel`, `/odom`, `/scan` en `base_scan`, `/tf` con `base_footprint` | llega en ~94 s |
| `go2` | Unitree Go2 (Menagerie, BSD-3) | De pie, trote y giro | `/cmd_vel` (como su «sport mode») y `/odom`; PD articular como su `LowCmd` | 1,75 m y 144° sin caerse |
| `crazyflie` | Crazyflie 2.1 (Menagerie, MIT) | Recorre 6 puntos de paso a 1 m | `/crazyflie/objetivo` (como el `go_to` de crazyswarm2), `/crazyflie/pose` y `/crazyflie/odom` | 6 de 6 a < 10 cm en ~24 s |

## Espacio

| Ejemplo | Modelo | Qué hace | Interfaz ROS | Resultado |
|---|---|---|---|---|
| `cubesat` | CubeSat 3U propio: paneles con muelle y tope, 3 ruedas, magnetopares; IMU, magnetómetro y sensor solar del catálogo | Detumbling desde 10°/s solo con magnetopares (B-cross con el sesgo del giróscopo estimado por TRIAD) y apuntado de los paneles al Sol con las ruedas | `/cubesat/imu`, `/mag`, `/sol`, `/sol_grueso`, `/ref_sol`, `/ref_campo`; `/cubesat/magnetopar`, `/cubesat/ruedas` (lockstep a 1 s) | < 0,05°/s a los 6854 s (2 órbitas: 11 354 s); al Sol a 0,24° |
| `servicio` | Satélite de servicio (420 kg) con brazo de 6 GDL y efector con pestillo, y cliente (156 kg) | El cliente llega derivando y girando; el brazo lo capta con la cámara de navegación, se acerca y lo engancha | `/servicio/agarradera`, `/servicio/efector`, `/servicio/velocidad_efector` (servo cartesiano, como MoveIt Servo), `/servicio/capturar`, `/servicio/momento` | captura en t = 44,7 s; momento angular del conjunto conservado al 0,0008 % |
| `estacion` | Maqueta de estación alrededor del puerto, en órbita real (J2, arrastre, Sol, propelente) | El caza acopla con `acoplar.py` | la de la mesa de aire (`/caza/…`, ver `api-rpo.md`) | acopla |
| `inspeccion` | El caza y la estación en órbita real | Una vuelta alrededor de la estación en órbita relativa natural (elipse 2:1 de Clohessy-Wiltshire), con la cámara apuntándole | `/caza/impulso` (Δv al controlador de propulsión), `/caza/rueda`, `/caza/pose_cenital` (lockstep a 1 s) | 369°, a ≥ 1,06 m, apuntando el 98 %; 11,9 mm/s de Δv |

## Mesa de aire

| Ejemplo | Qué hace | Resultado |
|---|---|---|
| `acople` | El robot de 04-robot-rpo acopla en la mesa con la API real (`api-rpo.md`) | acopla (hito 5) |

## Depuración y paridad (hito 17)

| Ejemplo | Qué hace | Resultado |
|---|---|---|
| `pausa-nav2` | Nav2 navega mientras `pausa_paso.py` pausa la simulación por `/darsena/pausa`, avanza 50 pasos por `/darsena/paso` y la reanuda | `/clock` se para, avanza 100 ms y Nav2 llega (SUCCEEDED) |
| `pausa-moveit` | Lo mismo con MoveIt moviendo el UR5e | las 4 posturas, < 1 mrad |
| `autodescripcion` | Genera el contrato ROS del TurtleBot3 en el almacén a partir de sus fichas (`npm run modelo -- describir`) y lo comprueba en vivo | los 5 topics, con su tipo, marco, tasa y QoS |
| `ursim-conexion` | El UR5e con `entorno:=real` contra el URSim oficial sin encenderlo: driver de UR, controladores y MoveIt planificando (`ursim` lo enciende y lo mueve; lo lanza el usuario) | 502 Hz de estados, 3 controladores activos, 4 de 4 posturas planificadas |
| `espejo` | El gemelo ajustado de la mesa sigue en vivo al «robot» (Dársena con un mundo aleatorizado) mientras `acoplar.py` lo acopla | 30 Hz, 0,47 cm de error mediano |
| `ursim` | El mismo UR5e con `entorno:=real` contra el URSim encendido: MoveIt lo mueve por 4 posturas | 4 de 4, error < 1 mrad |
