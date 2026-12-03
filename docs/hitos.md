# Hitos de Dársena

## Hito 0 · Prueba técnica: superado

### MuJoCo en WebAssembly
Paquete oficial `@mujoco/mujoco` 4.1.0 (Google DeepMind), versión de un solo hilo.

| Prueba | Resultado | Objetivo |
|---|---|---|
| Cuadrúpedo de 19 cuerpos con hasta 33 contactos, Node 24 (`npm run bench`) | 26 000 pasos/s (52× tiempo real con dt = 2 ms) | ≥ 500 Hz |
| Robot diferencial con lidar de 360 haces, Chrome, Web Worker | 49 700 pasos/s; la simulación va a 1,00× con física a 500 Hz | ≥ 500 Hz |
| Repetibilidad | Bit a bit entre ejecuciones, también tras guardar y restaurar el estado | — |

No hace falta ninguna alternativa (Rapier ni MuJoCo nativo).

### Navegador ↔ Zenoh ↔ ROS 2 Jazzy
Montaje: Windows 11 + WSL (Ubuntu 24.04), `rmw_zenohd` en tcp/7447 y zenohd 1.10.2 con el plugin `remote-api` en ws://localhost:10000.

| Prueba | Resultado | Objetivo |
|---|---|---|
| Ida y vuelta de un Twist a través de un nodo ROS (`npm run e2e` + `ejemplos/eco.py`), 200 mensajes | 200/200 · mediana 1,71 ms · p95 2,06 ms · un sentido ≈ 0,9 ms | < 20 ms |
| `/clock` hacia ROS | `ros2 topic echo /clock` lo recibe | — |
| `/imu` hacia ROS (`ejemplos/sesgo_imu.py`) | 200 Hz; σ medida 0,0034 rad/s, frente a 0,0034 rad/s del modelo | — |
| `/scan`, `/camera/image_raw` y `/camera/camera_info` hacia ROS | rclpy los deserializa sin errores; el lidar llega a 9,9 Hz | — |

Lo aprendido:
- `rmw_zenoh` acepta el adjunto tal como lo genera Dársena: secuencia, sello de tiempo y GID de 16 bytes con prefijo LEB128.
- Los hashes RIHS01 se aprenden bien de los tokens de presencia de los nodos ROS. Por eso un tipo solo se publica cuando algún nodo ROS lo usa.
- No hace falta el plan B (rosbridge).

Problemas resueltos por el camino:
- El cliente Zenoh rompe el preempaquetado de Vite. Se excluye, pero sus dependencias CommonJS sí se preempaquetan.
- El `setup.bash` de ROS no admite `set -u`.
- `add-apt-repository universe` estropeaba los repos planos de `sources.list`. Se ha quitado: en Ubuntu 24.04 universe ya viene activado.

## Hito 1 · Núcleo: superado
- Mundo y física determinista, con grabación y repetición comprobadas con huellas.
- IMU con modelo de error, `/clock` y `/tf`.
- Cámara de marcadores con distorsión, rolling shutter y latencia.
- Cámara renderizada en el Worker (`OffscreenCanvas` + Three.js): 320×240 con distorsión de Brown-Conrady y ruido aplicados en un shader, a 10 Hz de tiempo simulado. Sigue a 9,8 Hz aunque la pestaña no esté visible. Se publica en `/camera/image_raw` y `/camera/camera_info` (`plumb_bob`).
- Ejemplo ROS 2 (`ejemplos/sesgo_imu.py`) probado de extremo a extremo.

## Hito 2 · Robots móviles y drones: superado
Tres vehículos (`src/core/vehicles.ts`). Cada uno convierte `/cmd_vel` en mandos de actuadores y tiene su propia odometría:
- **Diferencial**: odometría de ruedas con error de escala y deslizamiento.
- **Ackermann a escala 1:10** (batalla 0,32 m): geometría de Ackermann exacta en las dos manguetas, diferencial trasero y odometría de bicicleta.
- **Cuadricóptero en X** (1,25 kg): control en cascada como el modo offboard de velocidad de PX4. Lazo PI de velocidad, PD de actitud y reparto a 4 motores; `/cmd_vel` lleva vx, vy, vz y la velocidad de guiñada.

Sensores en ROS: `/scan`, `/imu`, `/gps/fix` (`NavSatFix` con error correlado y latencia), `/odom`, `/tf` con `base_footprint` y los marcos de los sensores, y `/camera/*`.

| Prueba | Resultado |
|---|---|
| Diferencial + Nav2 (MPPI, NavFn) + SLAM: (2,0; −1,0) y (2,2; 1,5) rodeando la columna | SUCCEEDED en 6,6 y 11,4 s; error real de 23 y 16 cm |
| Ackermann + Nav2 (Smac Hybrid-A\*, Regulated Pure Pursuit) + SLAM: (2,5; −1,5) | SUCCEEDED en 6,0 s; error real de 31 cm (tolerancia de 30 cm medida con su odometría) |
| Dron desde ROS (`ros2 topic pub /cmd_vel`): subir 4 s a 0,5 m/s, avanzar 4 s a 0,5 m/s y parar | Sube a 1,96 m, avanza 1,9 m y mantiene la posición a 1,87 m |
| Tests (`tests/vehiculos.test.ts`) | Radio de giro de Ackermann = L / tan δ (±10 %) · el dron mantiene la altura (±2,5 cm) y sigue 1 m/s (±10 %) y 0,5 rad/s de guiñada (±0,1) |

Ajustes por el camino:
- El Worker ahora avanza según el tiempo real transcurrido; antes daba un número fijo de pasos por tick y se quedaba en 0,6× cuando un tick tardaba más.
- El servo de dirección era demasiado blando contra el rozamiento de los neumáticos.
- La guiñada del dron tenía poco amortiguamiento.

## Hito 3 · Brazos: superado
- **URDF**: `src/core/urdf.ts` convierte un URDF a MJCF. Soporta inercias (giradas al marco del cuerpo), articulaciones revolute, continuous, prismatic y fixed con límites, primitivas de colisión, colores y articulaciones `mimic` (que pasan a restricciones de igualdad). Añade un servo de posición por articulación y compensación de gravedad, y por defecto el robot no colisiona consigo mismo.
- **Brazo propio de 6 GDL con pinza paralela** (`src/core/robots/brazo.ts`): es la única descripción del robot. `npm run urdf` la escribe en `ejemplos/brazo/brazo.urdf` para MoveIt.
- **Control articular**: Dársena publica `/joint_states` a 100 Hz, incluida la articulación mimic, y ejecuta las trayectorias (`trajectory_msgs/JointTrajectory`) que le llegan por `/darsena/trayectoria`, con interpolación de Hermite en tiempo simulado.
- **MoveIt 2** (`ejemplos/brazo/`): `move_group` con OMPL y KDL. MoveIt manda las trayectorias a `relevo.py`, un servidor de acciones `FollowJointTrajectory` para el brazo y la pinza, y este se las pasa a Dársena por topic. No hace falta un paquete de configuración: todo está en `configuracion.py`.

| Prueba | Resultado |
|---|---|
| `coger.py`: MoveIt planifica y ejecuta abrir, encima, bajar, cerrar y levantar | Las 5 fases OK. El cubo sube de 0,420 a 0,565 m y en 15 s se mueve 1 mm |
| Tests (`tests/brazo.test.ts`, `tests/trayectoria.test.ts`) | La cinemática directa coincide con el URDF; las 6 articulaciones siguen su consigna (< 0,01 rad); la IK pone la pinza a < 1 cm; agarre de 10 cm sujeto 3 s (< 3 mm); trayectoria de 2 s seguida; `JointTrajectory` en CDR |

Problemas resueltos por el camino:
- MJCF lee los ángulos en grados por defecto: los límites del URDF (en radianes) bloqueaban las articulaciones a ±3°.
- MuJoCo no admite `quat` junto con `fullinertia`.
- MoveItPy se cae con `use_sim_time` por la QoS de `/clock`. El ejemplo usa la acción `/move_action` de `move_group`, la misma que RViz.

## Hito 4 · Laboratorio RPO: superado
- **Mesa de aire** (`mesa_rpo`): vidrio de 60×60 cm.
  - Caza de 1,5 kg con 8 válvulas de CO₂ de 0,2 N, rueda de reacción, IMU, ToF y sonda.
  - Objetivo con puerto de acople.
  - Cojinetes de aire modelados como un plano sin rozamiento con algo de arrastre del aire.
- **Órbita** (`orbita_rpo`): el mismo caza en 6 GDL, con 12 válvulas, en el marco de Hill de un objetivo en LEO de 400 km. La aceleración de Clohessy-Wiltshire se aplica en cada paso.
- **API común** con el robot real del subproyecto 04-robot-rpo: [`docs/api-rpo.md`](api-rpo.md).

| Prueba | Resultado |
|---|---|
| `ejemplos/rpo/acoplar.py` en la mesa (desde una esquina) | Acopla en 14,5 s |
| El mismo script, sin cambios, en órbita (3 m en V-bar) | Acopla en 85 s |
| Tests (`tests/rpo.test.ts`) | Dos válvulas dan a = 2F/m (±3 %); par puro sin desplazamiento; la rueda gira el cuerpo al revés; deriva libre de media órbita igual a la solución cerrada de CW (< 5 cm tras cientos de metros); acople detectado |

Problemas resueltos por el camino:
- La rueda, 1 cm por encima del plano de las válvulas, subía el centro de masas: en 6 GDL cada empuje hacía volcar al caza. Ahora está en el plano.
- Tras cambiar `qpos` a mano hay que llamar a `forward()` antes de leer posiciones o sensores.

## Hito 5 · Integración en Próxima: superado
- Dársena es el submódulo `simulador/` de Próxima. `npm run build` de Próxima la compila dentro de la web y del APK; si el submódulo no está, usa la web publicada. La CI de Próxima trae el submódulo y lo compila.
- Pestaña «Simulador» en Próxima con 6 proyectos guiados: sesgo de la IMU, deriva de la odometría, Nav2, brazo con MoveIt, acople en la mesa de aire y guiado de Hill. Cada uno enlaza a sus lecciones y abre su escena (`?escena=`). Tiene una parte sin ROS y otra con ROS, y al marcarlo hecho da XP. El Laboratorio de Próxima enlaza al simulador.
- «Grabar datos»: un CSV con cada medida (IMU, GPS, odometría, pose cenital) junto a su verdad, para practicar estimación en Python (por ejemplo, un Kalman con la IMU simulada). En la app Android se guarda con el puente de Próxima.

## Criterios comunes
- **Un ejemplo ROS 2 por hito con un solo comando desde Windows**: `ejemplos\ejecutar.cmd <ejemplo>`: `latencia` (hito 0), `imu` (1), `nav2` y `nav2-ackermann` (2), `brazo` (3), `acople` y `acople-orbita` (4). Arranca el puente si no está en marcha, Dársena sin interfaz (una sola simulación: cierra las anteriores) y la parte ROS en WSL, y devuelve el código de salida del ejemplo.
- **Sensores de contacto y fuerza** (brazo): fuerza/par en la muñeca (`/ft_muneca`, 500 Hz, deriva del cero, ruido y saturación) y tacto en cada dedo (`/pinza/tacto_*`). Los tests comprueban que el tacto solo detecta el cubo agarrado, que la muñeca nota exactamente su peso al levantarlo (±20 %) y la σ del ruido.
- **Tests automáticos**: física frente a soluciones analíticas, estadística del ruido de cada sensor (IMU, GPS, lidar, cámara en píxeles, odometría, fuerza/par), repetibilidad bit a bit, latencia del puente (`npm run e2e`) y cada vehículo, brazo y laboratorio frente a su modelo.
- **Documentación en español; repos sin datos personales**: correo noreply y el hook `pre-commit`.
- **Atalaya**: comprobación diaria (tests, tipos y web, rendimiento ≥ 500 Hz) y release manual con la web en GitHub Pages, con los workflows públicos de `atalaya-ci`.
