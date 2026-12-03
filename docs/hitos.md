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

## Hito 2 · Robots móviles y drones: en curso

### Robot diferencial con Nav2: superado
Montaje:
- Simulación sin interfaz: `npm run headless`.
- `ejemplos/nav2/lanzar.sh`: `slam_toolbox` en modo online async más `navigation_launch.py` de Nav2 Jazzy con sus parámetros por defecto (MPPI, NavFn).
- `ejemplos/nav2/ir_a.py`: manda un objetivo con `nav2_simple_commander`.

| Objetivo (marco `map`) | Resultado de Nav2 | Posición real (verdad de la simulación) |
|---|---|---|
| (2,0; −1,0) | SUCCEEDED en 6,6 s | (1,87; −0,81): a 23 cm (tolerancia por defecto, 25 cm) |
| (2,2; 1,5), detrás de la columna | SUCCEEDED en 11,4 s | (2,30; 1,37): a 16 cm |

Problemas resueltos:
- `collision_monitor` necesita el marco `base_footprint` (REP-105); sin él, bloquea todos los mandos. Dársena lo publica.
- Saltos atrás de `/clock`: los envíos asíncronos al puente podían adelantarse entre sí, y ROS vaciaba el búfer de transformadas miles de veces. Ahora el puente los envía en cola y en orden: 0 saltos.
- El puente acepta `/cmd_vel` como `Twist` o como `TwistStamped`.

Falta:
- Ackermann y cuadricóptero.
- GPS publicado en ROS (el sensor ya existe).

## Hitos 3–5
Pendientes.
