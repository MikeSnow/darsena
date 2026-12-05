# Dársena

Simulador de robótica y RPO que corre en el navegador. Usa física MuJoCo compilada a WebAssembly, sensores con modelo de error explícito y un puente opcional con ROS 2 sobre Zenoh, sin DDS. Está pensado para pasar de lo aprendido en [Próxima](https://github.com/MikeSnow/proxima-academia) a proyectos serios, y para servir de banco de pruebas.

Quiere resolver lo que suele fallar con Gazebo:
- **Conexión con ROS**: ROS 2 con `rmw_zenoh`. El navegador habla Zenoh directamente, sin descubrimiento DDS ni multicast, y por tanto sin los problemas de red de Windows y WSL.
- **Sensores realistas**: cada sensor tiene un modelo de error explícito, configurable y reproducible con una semilla. Hay IMU (ruido blanco, sesgo que deriva, sesgo inicial), GPS (error correlado de Gauss-Markov y latencia), fuerza/par en la muñeca (deriva del cero, ruido y saturación), tacto en los dedos (ruido proporcional y umbral), lidar (ruido, ecos perdidos, cuantización), cámara de marcadores (intrínsecos, distorsión de Brown-Conrady, rolling shutter, latencia) y odometría (error de escala y deslizamiento).
- **Instalación**: para simular basta un navegador. El puente ROS es opcional y se instala con un solo script en WSL.
- **Estabilidad y repetibilidad**: la física avanza con paso fijo en un Web Worker y es determinista bit a bit. Se puede grabar, repetir y comprobar con huellas que la repetición es exacta.
- **Tiempo real medido**: cada paso de física se da en su instante (no a lotes) y el panel muestra el factor de tiempo real y el jitter. En modo lockstep la simulación espera al controlador de ROS en cada periodo y el resultado es repetible bit a bit con ROS en el lazo.

## Descargar y usar
**Windows, sin instalar nada:** descarga `darsena-windows-<versión>.zip` de [Releases](https://github.com/MikeSnow/darsena/releases), descomprímelo y haz doble clic en `Darsena.cmd`. Lleva dentro Node, la web compilada, MuJoCo y los modelos, y funciona sin internet. Se abre la página en http://localhost:5190; para pararlo, cierra la ventana negra.

**Desde el código** (Windows, Linux o macOS), con [Node.js](https://nodejs.org) 22 o posterior:
```
git clone https://github.com/MikeSnow/darsena.git
cd darsena
darsena.cmd        # Windows (o doble clic)
./darsena.sh       # Linux y macOS
```
La primera vez instala las dependencias (un par de minutos). Los modelos de terceros (UR5e, Go2, Crazyflie… de MuJoCo Menagerie) se descargan solos la primera vez que se usan, con su licencia, en `modelos/.cache/`.

**Navegador**: Edge o Chrome actualizados, con la aceleración por hardware activada (hace falta WebGL 2). Si la página dice que no puede dibujar en 3D, activa la aceleración o reinicia el navegador.

**ROS 2 (opcional)**: WSL con Ubuntu 24.04 (`wsl --install -d Ubuntu-24.04`) y, desde la carpeta de Dársena, `wsl -d Ubuntu-24.04 -- bash puente/instalar_wsl.sh` (instala ROS 2 Jazzy, `rmw_zenoh` y el puente; pide la contraseña de sudo). Luego, en la página, «▶ Arrancar ROS». Otra distribución: variable `DARSENA_WSL=<nombre>`.

Para preparar el .zip portable: `npm run paquete` (deja la carpeta y el .zip en `bench/paquete/`).

## Uso
En este ordenador, doble clic en **`darsena.cmd`**: compila la web, la sirve en http://localhost:5190 con aislamiento de origen cruzado (COOP/COEP) y abre el navegador. Desde la página se ve el estado del puente ROS y se puede arrancar. La versión de GitHub Pages y la de Próxima funcionan igual, pero sin aislamiento (el bucle espera con temporizadores, con más jitter).

```
npm install
npm run local      # lo mismo que darsena.cmd (--puerto, --sin-navegador)
npm run dev        # desarrollo, http://localhost:5175 (también aislada)
npm test           # física frente a soluciones analíticas, estadística de sensores, CDR, repetición y bucle de tiempo real
npm run bench      # rendimiento de la física en Node
npm run bench:paso # coste de cada paso (física + sensores) por escena
npm run headless   # la misma simulación sin navegador, conectada a ROS 2
npm run montecarlo -- --escena mesa_rpo --n 500   # campaña de acoples aleatorizados → informe HTML en bench/montecarlo/
npm run escenario  # los escenarios de escenarios/*.json (también corren en npm test)
npm run modelo -- lista | descargar [id] | añadir <ruta> | validar <id>   # biblioteca de modelos (UR5e de Menagerie…)
npm run headless -- --escenario escenarios/x.json   # un escenario v2; al guardarlo, se recarga en caliente
npm run gemelo     # ajusta la mesa a un robot con sus ensayos (o a uno simulado: --semilla 8) → bench/gemelo/parametros.json
```

**Aprendizaje por refuerzo** (Python en Windows, sin ROS): `npm run build:gym` y, con el entorno de `ejemplos/rl/requirements.txt`, `ejemplos/rl/entrenar.py` (PPO con 8 entornos en paralelo) y `ejemplos/rl/evaluar.py` (la política incluida acopla el 92 % de 100 mundos aleatorizados nuevos). El entorno es `ejemplos/rl/darsena_gym.py`: Gymnasium, y un `VecEnv` para Stable-Baselines3.
`npm run headless -- --escena brazo --modo real|lockstep|rapido [--periodo 0.001] [--dt 0.001] [--js-hz 1000] [--velocidad 1] [--duracion 60] [--informe f.json] [--sin-ros] [--eco]`

**La página**, como un editor 3D:
- **Abrir** (arriba): escenario nuevo (también uno de 100 × 100 m), un ejemplo o un escenario guardado. Todo se puede editar y guardar en `escenarios/`; ⏸ pausa (también <kbd>Espacio</kbd>) y ⟲ vuelve al instante 0.
- **Vista**: clic para seleccionar lo añadido; <kbd>M</kbd> mover, <kbd>G</kbd> girar, <kbd>Supr</kbd> borrar. Mover no recompila: la simulación sigue al manipulador sin retardo.
- **Izquierda**: el árbol de la escena (🌍 da el mundo: tamaño del suelo, gravedad, criterio de éxito) y «Añadir» (objetos, modelos, sensores; un URDF propio soltándolo en la vista o desde el topic `/robot_description`).
- **Derecha**: propiedades. En un brazo, un deslizador por articulación y «Guardar como postura inicial».
- **Abajo**: «Sensores» (lo que mide cada uno, con su topic y frecuencia), «ROS 2 · topics» (lo que entra y qué mueve, con un `ros2 topic pub` de ejemplo; lo que sale; el nombre de cada topic se cambia escribiéndolo encima), tiempo, depuración, grabar (CSV, MCAP, vídeo) y, solo en el laboratorio RPO, fallos.
- **Demos**: `escenarios/ur5e-ajedrez.json` (el UR5e mueve piezas de ajedrez) y `escenarios/crazyflie-cola.json` (dos drones en cola); se abren desde «Abrir» y corren solas.
- **ROS en la barra**: un punto de color dice si el puente (zenohd en WSL) está parado, arrancando o en marcha, si la página está conectada, cuántos nodos hay y cuántos mensajes van y vienen; «▶ Arrancar ROS» arranca el puente y se conecta (también `?ros=auto`).
- **Paneles**: sus bordes se arrastran para cambiar el tamaño (doble clic: el de por defecto); `?compacto=1` deja solo la vista y la barra.
- **Exportar**: el escenario (JSON), el modelo de MuJoCo con sus mallas (.zip) o un vídeo de la vista (WebM).

**Reloj** (selector «Reloj» en la página, `--modo` sin interfaz):
- **Tiempo real**: un paso en cada instante de pared. Windows solo despierta un hilo dormido cada ~15,6 ms, así que el último tramo se espera cediendo el turno sin dormir: preciso, pero ocupa un núcleo. El modo **eco** duerme siempre (menos CPU, más jitter).
- **Lockstep**: cada periodo de control la simulación espera un mando de ROS (`/cmd_vel`, `/joint_commands`, `/caza/valvulas` o `/caza/rueda`). Va tan rápido como el controlador, y dos ejecuciones dan la misma huella. Si un mando tarda, se reenvían los mensajes de esa frontera con el mismo sello.
- **Lo más rápido posible**: sin esperar a nada, para pruebas.

Para lazos rápidos con ROS usa el modo sin interfaz (Node): su jitter es de centésimas de ms. En el navegador la física va a 1,00× igual, pero el planificador del Worker mete parones de varios ms (ver [hito 6](docs/hitos.md)).
Escenas: robot diferencial (también con lidar 3D de 16 canales y cámara RGB-D con profundidad y segmentación: `diferencial_3d`), coche Ackermann 1:10, cuadricóptero, brazo de 6 GDL con pinza (cargado desde URDF), laboratorio RPO (mesa de aire, órbita con Hill, dos cazas a la vez y órbita «de verdad» con J2, arrastre, Sol, propelente y sensores espaciales), brazo con colisiones de mallas STL y cuadrúpedo. Admite URDF con mallas STL o glTF y mundos SDF sencillos. Todo lo que se publica se puede grabar en MCAP (para Foxglove o `ros2 bag`): botón «Grabar MCAP» o `npm run headless -- --mcap fichero.mcap`. Se conduce con <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> o las flechas; el dron, además, con <kbd>R</kbd>/<kbd>F</kbd> (subir y bajar) y <kbd>Q</kbd>/<kbd>E</kbd> (de lado).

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
ejemplos\ejecutar.cmd latencia | imu | nav2 | nav2-ackermann | brazo | acople | acople-orbita | control | lazo-1khz | lockstep
```
`control`, `lazo-1khz` y `lockstep` necesitan ros2_control y el controlador de 1 kHz (una vez):
```
wsl -d Ubuntu-24.04 -u root -- env SOLO=control-apt bash puente/instalar_wsl.sh
wsl -d Ubuntu-24.04 -- env SOLO=control bash puente/instalar_wsl.sh
```

Ejemplos por separado (en WSL, con `source /opt/ros/jazzy/setup.bash` y `export RMW_IMPLEMENTATION=rmw_zenoh_cpp`):
- `python3 ejemplos/sesgo_imu.py`: estima el sesgo y el ruido del giróscopo simulado.
- `bash ejemplos/nav2/lanzar.sh [diferencial|ackermann]` + `python3 ejemplos/nav2/ir_a.py 2.0 -1.0`: Nav2 con SLAM. El coche usa Smac Hybrid-A\* y Regulated Pure Pursuit.
- `ros2 launch ejemplos/brazo/moveit.launch.py` + `python3 ejemplos/brazo/coger.py`: MoveIt 2 coge el cubo de la mesa (escena «brazo»).
- `python3 ejemplos/rpo/acoplar.py`: acoplamiento con válvulas todo/nada y rueda de reacción, en la mesa de aire o en órbita (API en [`docs/api-rpo.md`](docs/api-rpo.md), la misma que la del robot real del subproyecto 04-robot-rpo).
- `python3 ejemplos/rpo/acoplar_fdir.py "en 12 valvula 5 abierta"`: acoplamiento en `orbita_real` con una válvula atascada: detección, aislamiento y recuperación del fallo.
- `python3 ejemplos/eco.py` + `npm run e2e`: mide la latencia del puente. Resultado de referencia: ≈ 0,9 ms por sentido.
- `ros2 launch ejemplos/control/control.launch.py` + `python3 ejemplos/control/mover.py`: ros2_control a 500 Hz con `topic_based_ros2_control` y un `joint_trajectory_controller` (escena «brazo», `--js-hz 500`).
- `ros2 run darsena_lazo lazo`: controlador en C++ que responde a cada `/joint_states` con un `/joint_commands` del mismo sello; Dársena mide la latencia del lazo (escena «brazo», `--dt 0.001 --js-hz 1000`). Hay una versión en Python (`ejemplos/lazo/lazo_1khz.py`), didáctica: rclpy no aguanta bien 1 kHz.

Dársena también publica `/camera/image_raw` y `/camera/camera_info`: una cámara de 320×240 con distorsión y ruido. En `diferencial_3d`, además, una D435 y una VLP-16 del catálogo de sensores, con el contrato de sus drivers (`realsense2_camera` y `velodyne`): `/camera/camera/color/image_raw` (rgb8), `/camera/camera/depth/image_rect_raw` (16UC1, mm), sus `camera_info`, `/tf_static` y `/velodyne_points`; y la segmentación en `/camera/camera/darsena/etiquetas` (16UC1). Nube a partir de la profundidad: `ros2 run depth_image_proc point_cloud_xyz_node --ros-args -r image_rect:=/camera/camera/depth/image_rect_raw -r camera_info:=/camera/camera/depth/camera_info -r points:=/camera/points`.

## En Próxima
Dársena es un submódulo de [Próxima](https://github.com/MikeSnow/proxima-academia), la academia RPO. Allí tiene su propia pestaña «Simulador», con proyectos guiados que unen las lecciones con estas escenas. El botón «Grabar datos» descarga un CSV con cada medida junto a su verdad, para practicar estimación en Python sin instalar ROS.

## Estructura
- `src/core/`: simulador (`sim.ts`), sensores, ruido, escenas MJCF, grabación y repetición.
- `src/ros/`: CDR, mensajes ROS 2, convenciones de `rmw_zenoh` y puente.
- [`docs/ejemplos.md`](docs/ejemplos.md): catálogo de ejemplos realistas (UR5e con MoveIt, TurtleBot3 con Nav2, Go2, Crazyflie, CubeSat, servicio en órbita, estación, inspección), cada uno con `ejemplos\ejecutar.cmd <ejemplo>`.
- `ros2/darsena_hardware`: Dársena como sistema de ros2_control (C++), para que los controladores y los launch valgan igual con el robot real (`entorno:=sim|real`); `ejemplos/contrato/` captura y compara grafos ROS con los contratos de los drivers.
- `src/escenarios/` y `escenarios/`: escenarios v2 (mundo, modelos, sensores, criterio de éxito), su validación, la recarga en caliente y el gestor de la página (`src/view/gestor.ts`).
- `src/sensores/`, `sensores/` y `contratos/`: catálogo de sensores por hoja de datos (IMU, lidar, RGB-D, GNSS, fuerza, espacio, codificadores) y contratos ROS de sus drivers reales, con su comprobador (`ejemplos/contrato/comprobar.py`).
- `src/modelos/` y `modelos/`: biblioteca de modelos (fichas, descarga de Menagerie, importadores, validador de inercias).
- `src/gemelo/`: ensayos de identificación y validación, ajuste de parámetros y reproducción (gemelo digital del robot de 04-robot-rpo).
- `src/core/mallas.ts` (STL y glTF), `src/core/sdf.ts` (mundos SDF), `src/ros/mcap.ts` (grabación MCAP), `escenarios/` (pruebas en JSON).
- `src/core/espacio/`: mecánica orbital (fuerzas, RK4, Kepler), movimiento relativo exacto en LVLH, entorno (Sol, sombra, campo magnético), sensores espaciales y la escena `orbita_real`. `src/core/fallos.ts`: inyección de fallos.
- `src/control/`: guiado de acople sin ROS, episodios, Monte Carlo y su informe. `src/core/aleatorizacion.ts`: aleatorización de dominio. `src/gym/servidor.ts`: entorno para Gymnasium.
- `src/tiempo/`: bucle de tiempo real paso a paso, lockstep, jitter y latencia del lazo.
- `src/worker.ts` (física en segundo plano), `src/camara.worker.ts` (cámara renderizada, aparte para no frenar la física) y `src/main.ts` (vista Three.js).
- `src/local/servidor.ts`: servidor local con aislamiento y API del puente (`darsena.cmd`).
- `puente/`: instalación y arranque del puente en WSL. `ejemplos/`: nodos ROS 2.
- `docs/hitos.md`: plan y resultados de cada hito.

## Licencia
Apache-2.0. Usa MuJoCo (Apache-2.0), Three.js (MIT) y Zenoh (EPL-2.0 / Apache-2.0).

## Contacto
Abre una [issue](https://github.com/MikeSnow/darsena/issues) o escríbeme a través de mi [perfil de GitHub](https://github.com/MikeSnow).
