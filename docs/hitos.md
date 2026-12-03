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

## Hito 1 · Núcleo: casi completo
Hecho:
- Mundo y física determinista, con grabación y repetición comprobadas con huellas.
- IMU con modelo de error, `/clock` y `/tf`.
- Cámara de marcadores con distorsión, rolling shutter y latencia.
- Cámara renderizada: Three.js a 320×240 con distorsión de Brown-Conrady y ruido aplicados en un shader. Se publica en `/camera/image_raw` y `/camera/camera_info` (`plumb_bob`).
- Ejemplo ROS 2 (`ejemplos/sesgo_imu.py`) probado de extremo a extremo.

Falta:
- La cámara renderizada se dibuja en el bucle de animación de la página, y Chrome lo ralentiza cuando la pestaña no está visible: unos 0,6 Hz en segundo plano frente a 10 Hz en primer plano. Hay que moverla al Worker con `OffscreenCanvas`.

## Hitos 2–5
Pendientes. El robot diferencial con lidar, odometría y GPS ya existe como base del hito 2.
