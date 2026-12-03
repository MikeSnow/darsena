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

## Hitos 3–5
Pendientes.
