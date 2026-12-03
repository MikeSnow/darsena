# Dársena

Simulador de robótica y RPO que corre en el navegador. Usa física MuJoCo compilada a WebAssembly, sensores con modelo de error explícito y un puente opcional con ROS 2 sobre Zenoh, sin DDS. Está pensado para pasar de lo aprendido en [Próxima](https://github.com/MikeSnow/proxima-academia) a proyectos serios, y para servir de banco de pruebas.

Quiere resolver lo que suele fallar con Gazebo:
- **Conexión con ROS**: ROS 2 con `rmw_zenoh`. El navegador habla Zenoh directamente, sin descubrimiento DDS ni multicast, y por tanto sin los problemas de red de Windows y WSL.
- **Sensores realistas**: cada sensor tiene un modelo de error explícito, configurable y reproducible con una semilla. Hay IMU (ruido blanco, sesgo que deriva, sesgo inicial), GPS (error correlado de Gauss-Markov y latencia), fuerza/par en la muñeca (deriva del cero, ruido y saturación), tacto en los dedos (ruido proporcional y umbral), lidar (ruido, ecos perdidos, cuantización), cámara de marcadores (intrínsecos, distorsión de Brown-Conrady, rolling shutter, latencia) y odometría (error de escala y deslizamiento).
- **Instalación**: para simular basta un navegador. El puente ROS es opcional y se instala con un solo script en WSL.
- **Estabilidad y repetibilidad**: la física avanza con paso fijo en un Web Worker y es determinista bit a bit. Se puede grabar, repetir y comprobar con huellas que la repetición es exacta.

## Uso
```
npm install
npm run dev        # http://localhost:5175
npm test           # física frente a soluciones analíticas, estadística de sensores, CDR y repetición
npm run bench      # rendimiento de la física en Node
npm run headless   # la misma simulación sin navegador, conectada a ROS 2 (--escena, --semilla, --velocidad, --duracion)
```
Escenas: robot diferencial, coche Ackermann 1:10, cuadricóptero, brazo de 6 GDL con pinza (cargado desde URDF), laboratorio RPO (mesa de aire y órbita con Hill) y cuadrúpedo. Se conduce con <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> o las flechas; el dron, además, con <kbd>R</kbd>/<kbd>F</kbd> (subir y bajar) y <kbd>Q</kbd>/<kbd>E</kbd> (de lado).

## Puente ROS 2 (opcional)
1. Una sola vez, en WSL. No hace falta la contraseña de `sudo`: la primera parte entra como root.
   ```
   wsl -d Ubuntu-24.04 -u root -- env SOLO=ros bash puente/instalar_wsl.sh
   wsl -d Ubuntu-24.04 -- env SOLO=zenoh bash puente/instalar_wsl.sh
   ```
2. Arrancar el puente: doble clic en `puente\arrancar.cmd`.
3. En Dársena, pulsa «Conectar con zenohd».

Dársena publica `/clock`, `/imu`, `/scan`, `/gps/fix`, `/odom`, `/tf`, `/camera/*`, `/joint_states`, `/ft_muneca` y `/pinza/tacto_*`, y escucha `/cmd_vel` (`Twist` o `TwistStamped`). En el dron, `/cmd_vel` lleva vx, vy, vz y la velocidad de guiñada.

`rmw_zenoh` solo entrega un mensaje si su clave lleva el hash exacto del tipo (RIHS01). Dársena aprende esos hashes de los tokens de presencia de los nodos ROS. Por eso un topic empieza a publicarse cuando hay al menos un nodo ROS que lo usa: por ejemplo, cualquier nodo con `use_sim_time` hace que se publique `/clock`. El panel indica qué tipos siguen esperando su hash.

**Un solo comando desde Windows** por ejemplo. Arranca el puente si hace falta, Dársena sin interfaz con la escena adecuada y la parte ROS:
```
ejemplos\ejecutar.cmd latencia | imu | nav2 | nav2-ackermann | brazo | acople | acople-orbita
```

Ejemplos por separado (en WSL, con `source /opt/ros/jazzy/setup.bash` y `export RMW_IMPLEMENTATION=rmw_zenoh_cpp`):
- `python3 ejemplos/sesgo_imu.py`: estima el sesgo y el ruido del giróscopo simulado.
- `bash ejemplos/nav2/lanzar.sh [diferencial|ackermann]` + `python3 ejemplos/nav2/ir_a.py 2.0 -1.0`: Nav2 con SLAM. El coche usa Smac Hybrid-A\* y Regulated Pure Pursuit.
- `ros2 launch ejemplos/brazo/moveit.launch.py` + `python3 ejemplos/brazo/coger.py`: MoveIt 2 coge el cubo de la mesa (escena «brazo»).
- `python3 ejemplos/rpo/acoplar.py`: acoplamiento con válvulas todo/nada y rueda de reacción, en la mesa de aire o en órbita (API en [`docs/api-rpo.md`](docs/api-rpo.md), la misma que la del robot real del subproyecto 04-robot-rpo).
- `python3 ejemplos/eco.py` + `npm run e2e`: mide la latencia del puente. Resultado de referencia: ≈ 0,9 ms por sentido.

Dársena también publica `/camera/image_raw` y `/camera/camera_info`: una cámara de 320×240 con distorsión y ruido.

## En Próxima
Dársena es un submódulo de [Próxima](https://github.com/MikeSnow/proxima-academia), la academia RPO. Allí tiene su propia pestaña «Simulador», con proyectos guiados que unen las lecciones con estas escenas. El botón «Grabar datos» descarga un CSV con cada medida junto a su verdad, para practicar estimación en Python sin instalar ROS.

## Estructura
- `src/core/`: simulador (`sim.ts`), sensores, ruido, escenas MJCF, grabación y repetición.
- `src/ros/`: CDR, mensajes ROS 2, convenciones de `rmw_zenoh` y puente.
- `src/worker.ts` (física en segundo plano) y `src/main.ts` (vista Three.js).
- `puente/`: instalación y arranque del puente en WSL. `ejemplos/`: nodos ROS 2.
- `docs/hitos.md`: plan y resultados de cada hito.

## Licencia
Apache-2.0. Usa MuJoCo (Apache-2.0), Three.js (MIT) y Zenoh (EPL-2.0 / Apache-2.0).

## Contacto
Abre una [issue](https://github.com/MikeSnow/darsena/issues) o escríbeme a través de mi [perfil de GitHub](https://github.com/MikeSnow).
