# Hitos de Dársena

## Hito 0 · Prueba técnica

### MuJoCo en WebAssembly: superado
Paquete oficial `@mujoco/mujoco` 4.1.0 (Google DeepMind), versión de un solo hilo.

| Prueba | Resultado | Objetivo |
|---|---|---|
| Cuadrúpedo de 19 cuerpos con hasta 33 contactos, Node 24 (`npm run bench`) | 26 000 pasos/s (52× tiempo real con dt = 2 ms) | ≥ 500 Hz |
| Robot diferencial con lidar de 360 haces, Chrome, Web Worker | 49 700 pasos/s; la simulación va a 1,00× con física a 500 Hz | ≥ 500 Hz |
| Repetibilidad | Bit a bit entre ejecuciones, también tras guardar y restaurar el estado | — |

No hace falta ninguna alternativa (Rapier ni MuJoCo nativo).

### Navegador ↔ Zenoh ↔ ROS 2: pendiente de instalar ROS 2 en WSL
Hecho y probado sin ROS:
- Serialización CDR y mensajes `Clock`, `Imu`, `LaserScan`, `Odometry`, `TFMessage` y `Twist`. Los tests comprueban los bytes exactos.
- Convenciones de `rmw_zenoh`: clave de datos, tokens de presencia, aprendizaje del hash RIHS01 y adjunto con secuencia, sello de tiempo y GID.
- Puente en el Worker. El cliente Zenoh solo se carga al conectar, así que el simulador no depende de él.
- Scripts `puente/instalar_wsl.sh` y `puente/arrancar.cmd`. Usan zenohd 1.10.2 con el plugin `remote-api` de la misma versión que el cliente del navegador.

Falta, y solo se puede hacer con ROS 2 instalado:
- Comprobar de extremo a extremo `/clock`, `/tf` e `/imu` hacia ROS y `/cmd_vel` desde ROS, con menos de 20 ms de latencia local.
- Confirmar el formato del adjunto de `rmw_zenoh` (sobre todo cómo serializa el GID).

Si falla, el plan B es rosbridge.

## Hito 1 · Núcleo: en curso
- Hecho: mundo, física determinista, IMU con modelo de error, `/clock`, `/tf`, grabación y repetición con huellas, y cámara de marcadores con distorsión, rolling shutter y latencia.
- Falta: imagen renderizada de la cámara (Three.js a un render target), `/camera/image` y el ejemplo ROS de punta a punta.

## Hitos 2–5
Pendientes. El robot diferencial con lidar, odometría y GPS ya existe como base del hito 2.
