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

---

# Goal 2 · Dársena local en tiempo real y espacio de verdad (hitos 6–11)

Planteado el 2026-12-03. Dársena pasa a ser ante todo un **entorno local** en este ordenador: un servidor propio con aislamiento de origen cruzado (COOP/COEP), MuJoCo multihilo, el puente ROS y las herramientas de un solo comando. La web de GitHub Pages y la pestaña de Próxima siguen funcionando en modo de un hilo (se detecta con `crossOriginIsolated`), pero dejan de ser la referencia.

**Qué significa «tiempo real» aquí.** Ni Windows ni el navegador son un sistema de tiempo real estricto. Lo que se garantiza y se mide es:
1. **Ritmo**: factor de tiempo real (RTF) de 1,00× sostenido con sensores pesados.
2. **Jitter**: cada paso y cada mensaje sale a su hora, con el jitter medido (p50/p99).
3. **Sincronía**: un modo lockstep en el que la simulación espera al controlador de ROS, repetible bit a bit.

**Punto de partida.** La física no es el cuello de botella (26 000 pasos/s). Sí lo es el bucle: el Worker avanza a lotes cada 16 ms (`src/worker.ts`, `setInterval`) y el modo sin interfaz cada 5 ms (`src/headless.ts`). Un `/cmd_vel` espera hasta 16 ms y los sensores salen a ráfagas.

## Hito 6 · Entorno local y tiempo real: superado (salvo el jitter en el navegador)
- **`darsena.cmd` / `npm run local`**: servidor local (Vite en desarrollo, `vite preview` en uso diario) con cabeceras COOP/COEP. Abre el navegador, arranca el puente si hace falta y muestra en una página de estado qué está en marcha (simulación, zenohd, nodos ROS).
- **MuJoCo multihilo** (`@mujoco/mujoco/mt`) cuando la página está aislada. Si no, se usa la versión de un hilo, igual que en Pages o Próxima.
- **Bucle nuevo**: paso a paso con `Atomics.wait` sobre un `SharedArrayBuffer` (con `MessageChannel` como respaldo), en lugar de lotes por `setInterval`. Los mandos de ROS se aplican en el paso siguiente a su llegada y cada sensor se publica en su instante.
- **Tres modos de reloj**: tiempo real, lockstep con ROS (espera el mando del controlador en cada periodo de control) y lo más rápido posible.
- **ros2_control** con `topic_based_ros2_control`, con ejemplo de lazo de posición del brazo y de actitud del caza.
- **Panel de tiempo real**: RTF, jitter de paso y de publicación (p50/p99/máx.), pasos atrasados y latencia del puente.

| Criterio | Objetivo |
|---|---|
| RTF con el cuadrúpedo y la cámara activa | 1,00 ± 1 % durante 10 min |
| Jitter del paso de física (p99) | < 1 ms en local |
| Lazo cerrado con ROS (`ejemplos\ejecutar.cmd lazo-1khz`) | 1 kHz durante 60 s sin mensajes perdidos; latencia de mando p99 < 3 ms |
| Lockstep con un nodo ROS | dos ejecuciones dan la misma huella bit a bit |
| Multihilo frente a un hilo, escena pesada | mejora medida y documentada en `npm run bench:hilos` |

### Resultado: superado en el modo sin interfaz; en el navegador, RTF sí y jitter no

Hecho:
- **`darsena.cmd`** (`npm run local`, `src/local/servidor.ts`): compila y sirve la web en http://localhost:5190 con COOP/COEP y abre el navegador. La página muestra si el puente está en marcha, qué nodos ROS hay y un botón para arrancar el puente. Solo atiende a este ordenador.
- **Bucle paso a paso** (`src/tiempo/bucle.ts`), común al Worker y a Node. Duerme en grueso con `Atomics.wait` cuando sobra tiempo y termina cediendo el turno, para no depender de la granularidad del temporizador de Windows (~15,6 ms medidos, también con `Atomics.wait`). Entre paso y paso atiende los mensajes: un mando se aplica en el paso siguiente, no en el siguiente lote.
- **Tres modos de reloj** (y eco): selector en la página y `--modo` sin interfaz.
- **Lockstep** (`SimRunner.setLockstep`): cada periodo espera un mando de ROS (`/cmd_vel`, `/joint_commands`, `/caza/valvulas`, `/caza/rueda`). Cuenta como mucho uno por frontera, ignora los mandos con sello atrasado y, si el mando tarda más de 1 s, reenvía lo publicado en esa frontera con el mismo sello (al principio Dársena aún no conoce el hash del tipo y el primer mensaje no sale). `--espera-max` para no quedarse colgado.
- **ros2_control**: Dársena acepta `/joint_commands` (`sensor_msgs/JointState`, como `topic_based_ros2_control`). Ejemplo `control`: controller_manager a 500 Hz con `joint_trajectory_controller`. El lazo de actitud del caza con ros2_control pasa al hito 7, con la dinámica de actitud.
- **Panel**: RTF, jitter p50/p99/máx., resincronizaciones, modo de espera y si la página está aislada.
- **Cámara renderizada en su propio Worker** (`src/camara.worker.ts`): el render y `readPixels` ya no paran la física. La imagen lleva el sello del instante en que se tomó la pose.
- **Lidar con `mj_multiRay`**: un barrido de 360 haces pasa de ~2 ms a ~0,2 ms, con distancias idénticas (y el mismo orden de llamadas al Rng: las grabaciones no cambian).
- `--dt` para cambiar el paso (1 ms para publicar a 1 kHz), `--sin-ros`, `--informe` (JSON con huella, bucle y lazo) y `npm run bench:paso` (coste de cada paso por escena).

| Prueba | Resultado |
|---|---|
| RTF, Node, diferencial con lidar, 30 s | 1,000 |
| RTF, Edge, diferencial con cámara y lidar, 60 s | 1,000 (0,9997 en la primera versión) |
| RTF, Edge, cuadrúpedo con cámara, 10 min (ventana visible) | **0,99998** de media ✓ · jitter p99 3,8 ms, máx. 6,8 ms · 0 resincronizaciones |
| Jitter del paso, Node (sin interfaz) | p50 0,01 ms · **p99 0,06–0,13 ms** · máx. 2,2–2,6 ms ✓ |
| Jitter del paso, Edge, pestaña visible | p50 0,01 ms · **p99 4,1 ms** · máx. 15 ms ✗ |
| Jitter del paso, Edge, antes de sacar la cámara del Worker | p99 23 ms · máx. 61 ms |
| `ejecutar.cmd lazo-1khz`: brazo, `--dt 0.001 --js-hz 1000`, controlador C++ | 62 002 mandos en 62 s · **0 perdidos** · latencia p50 0,62 ms, **p99 1,16 ms**, máx. 3,6 ms ✓ |
| El mismo lazo con el controlador en Python (rclpy) | p50 1,24 ms · p99 13 ms. Python con Python dentro de WSL, sin Dársena: p99 10 ms (el límite es rclpy) |
| `ejecutar.cmd lockstep`: 5 s a 1 kHz, dos veces, controlador C++ en el lazo | huella `f625a3b6` las dos veces ✓ · 5 s simulados en 4 s de pared · espera al controlador p99 1,3 ms |
| `ejecutar.cmd control`: ros2_control a 500 Hz, dos trayectorias de 3 s | las dos con código 0 y las 6 articulaciones en su objetivo ✓ |
| Multihilo (`npm run bench:hilos`, 200–400 cajas, 800–1600 contactos) | **no compensa**: el pool de 2–8 hilos va ~30× más lento en Node (35–51 Hz frente a 1561 Hz), y en un Worker del navegador se bloquea. Se queda la versión de un hilo |
| Tests (`tests/tiempo.test.ts`, reloj de pared falso) | paso a su hora (< 0,01 ms) y 1,00×; duerme en grueso con periodos largos; resincroniza tras un bloqueo; un mando se aplica en el paso siguiente; lockstep con retardos aleatorios del controlador da la misma huella (y sin lockstep, distinta); reenvío de frontera, mandos atrasados y duplicados; latencia y pérdidas del lazo |

Lo aprendido:
- **El navegador no da jitter submilisegundo en Windows.** Ni sin cámara ni sin vista (p99 7,4 ms con la ventana tapada): el planificador del Worker mete parones de varios ms. La física va igual a 1,00×, pero los lazos rápidos con ROS deben ir en el modo sin interfaz. Es lo que hace `ejecutar.cmd`.
- **Las medidas del navegador se toman sin depurador.** Con la extensión del navegador conectada, el WASM no pasa al compilador optimizado y todo va unas 4 veces más lento. Por eso la página manda sus medidas al servidor local (`?medir=tiempo-real&duracion=60` → `bench/.informes.jsonl`).
- **Zenoh agrupa mensajes**: Dársena publica con `express: true`.
- **rclpy no sirve para 1 kHz.** Los controladores rápidos de ejemplo van en C++.
- En el hito 0, «1,00×» era una media: por dentro el bucle iba a lotes de 16 ms.

## Hito 7 · Espacio de verdad: superado
- **Propagador orbital no lineal** (RK4/RK45 en tiempo de simulación) con J2, resistencia atmosférica (atmósfera exponencial), presión de radiación solar y eclipse (cilíndrico y cónico). Movimiento relativo por diferencia de dos órbitas, frente a CW, para ver dónde falla la aproximación lineal.
- **Dinámica de actitud** con ruedas de reacción (saturación y desaturación), magnetopares y pares de gradiente de gravedad.
- **Propelente**: la masa y la inercia cambian al gastarlo; se registran Δv y consumo.
- **Sensores espaciales**: star tracker (catálogo reducido, ruido por eje y pérdida por deslumbramiento solar), sensor solar, magnetómetro (dipolo inclinado) y GNSS orbital. Cada uno lleva su modelo de error y un test estadístico.
- **Cámara de navegación relativa** con iluminación real: sol, sombra y eclipse sobre el objetivo.
- **Inyección de fallos** programable: válvula atascada abierta o cerrada, salto en el sesgo de la IMU, rueda que se para, pérdida de sensor.

| Criterio | Objetivo |
|---|---|
| Propagador con solo dos cuerpos frente a Kepler | < 1 m tras 10 órbitas |
| Deriva del nodo por J2 | coincide con la fórmula analítica (±1 %) |
| Movimiento relativo no lineal frente a CW a 100 m | diferencia < 1 cm en una órbita; crece con la distancia como se espera (ver resultado: la física da 1,4 cm) |
| Ejemplo `acople-orbita` con propelente y fallo de válvula | el guiado lo detecta y acopla, o aborta de forma segura |

### Resultado: superado

Hecho (`src/core/espacio/`, escena `orbita_real`):
- **Propagador** (`orbita.ts`): dos cuerpos, J2, arrastre (atmósfera exponencial por tramos de Vallado, girando con la Tierra), presión de radiación con sombra cilíndrica o cónica (umbra y penumbra) y posición del Sol (Astronomical Almanac). RK4 de paso fijo, conversiones de Kepler y deriva analítica del nodo.
- **Movimiento relativo exacto** (`relativo.ts`): marco LVLH con su velocidad angular (incluida la componente fuera del plano por J2) y su derivada; a_rel = R·(a_caza − a_obj) − ω̇×p − 2ω×v − ω×(ω×p). MuJoCo integra el caza en LVLH con esa aceleración en vez de la de CW.
- **Entorno** (`entorno.ts`): hora sidérea y campo magnético (dipolo inclinado de IGRF-14).
- **Sensores espaciales** (`sensores.ts`), cada uno con su modelo de error y su test estadístico: star tracker, sensor solar, magnetómetro y GNSS orbital. Por ROS: `/caza/star_tracker`, `/caza/sol`, `/caza/magnetometro`, `/caza/gnss` (ver [`api-rpo.md`](api-rpo.md)).
- **Actitud**: par de gradiente de gravedad, magnetopares (`/caza/magnetopar`, m × B) y rueda saturada a 600 rad/s. El giróscopo mide el giro inercial.
- **Propelente**: 0,2 kg de CO₂ con Isp 45 s; la masa y la inercia del caza bajan en MuJoCo; sin propelente no hay empuje. Se registran Δv y consumo; `/caza/propelente`.
- **Cámara de navegación** en el morro del caza, con la luz del Sol en su dirección real (LVLH) y la sombra de la Tierra.
- **Fallos** (`src/core/fallos.ts`), en todas las escenas: válvula atascada abierta o cerrada, rueda parada, salto en el sesgo del giróscopo y sensor perdido. Se programan en tiempo simulado (repetibles) por ROS (`/darsena/fallo`), desde la página o desde un test.
- **FDIR de ejemplo** (`ejemplos/rpo/acoplar_fdir.py`, `ejecutar.cmd acople-fallo`): calibra el sesgo del acelerómetro, detecta una válvula que no obedece (residuo de aceleración persistente 0,5 s frente a la orden en vigor en el instante de cada medida), la aísla con el signo del giro no explicado, abre la válvula pareja que anula su fuerza y su par, y sigue con el reparto sin par que mejor da la fuerza pedida. Aborta si el propelente baja de la reserva.
- **`/clock` a 50 Hz** en todas las escenas (en órbita, con pasos de 20 ms, salía a 5 Hz: los temporizadores de ROS con tiempo simulado no podían ir más rápido, y el control de `acoplar.py` iba a 5 Hz en vez de a 20 Hz).

| Prueba | Resultado |
|---|---|
| Dos cuerpos con RK4 (h = 2 s) frente a Kepler, 10 órbitas, e = 0,01 | **0,28 mm** ✓ (objetivo < 1 m) |
| Deriva del nodo por J2 (órbita de la Estación, un día) | −5,0089°/día frente a −5,0023°/día analíticos: **0,13 %** ✓ |
| Relativo exacto en LVLH frente a dos órbitas propagadas en ECI (J2, arrastre y radiación de cada uno), 100 m, una órbita | **3 mm** ✓ |
| No lineal frente a CW, órbita circular, a 0,1 · 1 · 10 km, una órbita | 1,39 cm · 1,39 m · 138 m: crece con el cuadrado de la distancia y es exactamente la deriva de segundo orden 3π·x₀²/a ✓ (el «< 1 cm» del plan era una estimación; la física da 1,4 cm) |
| Sensores (20 000 muestras) | star tracker 5″/40″, sensor solar 0,5°, magnetómetro 100 nT y GNSS 5 m / 5 cm/s, todos a ±5 %; sesgos y latencia como en el modelo ✓ |
| Campo magnético a 400 km | 24,7 µT en el ecuador magnético y el doble sobre los polos ✓ |
| Escena `orbita_real` (`tests/orbita_real.test.ts`) | ṁ = F/(Isp·g₀) por válvula; sin propelente solo queda Coriolis; giróscopo inercial = n; star tracker < 1′ con el Sol a 77°; fallos programados; rueda saturada; repetible bit a bit ✓ |
| `ejecutar.cmd acople-real` (órbita «de verdad», sin fallos) | acopla ✓ |
| `ejecutar.cmd acople-fallo`: válvula 5 (lateral) atascada a los 12 s | la aísla en < 1 s y **acopla** con 0,10–0,17 kg de propelente ✓ |
| La válvula 2 (eje de aproximación) atascada a los 8 s | la aísla bien; con fuerzas en diagonal no consigue la aproximación final y **aborta de forma segura** al llegar a la reserva (0,03 kg) ✓ |
| La válvula 2 atascada a los 25 s (en la aproximación final) | la aísla y acopla |

Lo aprendido:
- **Las falsas alarmas del FDIR** venían del sesgo del acelerómetro (0,02 m/s²), de comparar cada medida con la última orden en vez de con la que actuaba cuando se tomó y de los roces con el objetivo (impulsos cortos). Se arreglan con calibración, historial de órdenes y persistencia.
- **Con una válvula suelta en un eje aparece un par** de 0,014 N·m que satura la rueda en unos segundos; hay que elegir combinaciones de válvulas sin par.
- **Coriolis se nota**: a 2,7 m/s en LVLH son 6·10⁻³ m/s².
- **Los sensores de MuJoCo** leídos tras `mj_step` dan el estado del principio del paso.
- **Un `/acople` que no cuadra con el guiado** (llegaba alguno de una simulación anterior) se ignora: solo vale en la aproximación final.
- El lazo de actitud del caza con ros2_control (pendiente del hito 6) no se hace: ros2_control está pensado para articulaciones y el caza (válvulas todo/nada, rueda, IMU, star tracker) encaja mejor con topics.

## Hito 8 · RL y Monte Carlo: superado (salvo el escalado con 8 entornos)
- **Interfaz Gymnasium** en Python (`darsena_gym`) sobre N simulaciones sin interfaz en paralelo (procesos de Node o `worker_threads`) conectadas por Zenoh. `reset(seed)` y `step(action)` en lockstep.
- **Aleatorización de dominio** declarada por escena: masa, inercia, empuje de válvulas, ruido, rozamiento del aire y retardo.
- **Campañas Monte Carlo**: `npm run montecarlo -- --escena orbita_rpo --n 500` genera un informe HTML local con dispersiones (error final, Δv, tiempo) y los casos que fallan, todos reproducibles con su semilla.
- **Ejemplo de RL de acople** (PPO con Stable-Baselines3) en la mesa de aire, base del sim-to-real de 04-robot-rpo.

| Criterio | Objetivo |
|---|---|
| Pasos/s agregados con 8 entornos en paralelo | ≥ 8× uno solo, menos un 20 % |
| Misma semilla | misma trayectoria bit a bit |
| PPO en la mesa de aire | acopla en ≥ 90 % de 100 episodios aleatorizados |

### Resultado

Hecho:
- **Aleatorización de dominio** (`src/core/aleatorizacion.ts`), declarada por escena: masa e inercia del caza, empuje de cada válvula por separado, arrastre de los cojinetes, ruido y retardo de la cámara cenital, posición y rumbo iniciales y posición del objetivo. Todo sale de la semilla del episodio.
- **Episodios sin ROS** (`src/control/`): el guiado de `acoplar.py` portado a TypeScript (`acople.ts`), que solo usa medidas con ruido y retardo, y `correrEpisodio`, repetible bit a bit con su semilla.
- **Monte Carlo** (`npm run montecarlo -- --escena mesa_rpo --n 500`): episodios repartidos entre `worker_threads` e informe HTML local en `bench/montecarlo/` con las cifras principales, los histogramas (tiempo, Δv, velocidad de acople, distancia de los fallos) y cada fallo con el comando que lo repite (`--semilla <s> --n 1`).
- **Entorno Gymnasium** (`ejemplos/rl/darsena_gym.py`): `DarsenaAcople` (gymnasium.Env) y `VecDarsena` (VecEnv de Stable-Baselines3), cada entorno un proceso de Node (`src/gym/servidor.ts`) que avanza en lockstep. **Cambio respecto al plan**: tuberías stdin/stdout en vez de Zenoh. Por el puente, cada ida y vuelta cuesta ~1 ms; por una tubería, decenas de µs, y el RL necesita millones de pasos. Además no hace falta WSL. La observación usa solo lo que tendría el robot real (cámara cenital y giróscopo); la recompensa, la verdad.
- **PPO** (`ejemplos/rl/entrenar.py`, `evaluar.py`): red de 128×128, acción discreta de 27 (fuerza en x, en y y par de la rueda, cada una −1/0/+1), 10 Hz. 3 millones de pasos con 8 entornos en ~35 min. La política entrenada está en `ejemplos/rl/modelos/ppo_acople.zip`.

| Prueba | Resultado |
|---|---|
| Misma semilla y mismas acciones (Gymnasium) | misma trayectoria bit a bit ✓; otra semilla, otra ✓ |
| Episodio de Monte Carlo con la misma semilla | misma huella y mismo mundo ✓ |
| Pasos/s con 8 entornos frente a uno | **2,9×** (2 475 frente a 865 pasos/s) ✗, objetivo ≥ 6,4×. Ver abajo |
| PPO en la mesa, 100 episodios aleatorizados que no ha visto (semillas 100 000–100 099) | **92 %** ✓ · 1 choque · acopla en 2,6 s (mediana) con 0,73 m/s de Δv |
| El guiado PD clásico en esos mismos 100 mundos (límite de 30 s) | 59 % · 13,9 s · 6,7 m/s de Δv |
| Monte Carlo del guiado PD en la mesa, 200 episodios (límite de 60 s) | 72,5 % en 8,4 s de pared con 18 hilos. Falla sobre todo con el caza mal orientado al empezar (±2–2,7 rad) |
| Monte Carlo del guiado PD en la órbita de Hill, 100 episodios (de 2 a 4 m) | 79 %; 11 acaban en un choque tan rápido que la física se vuelve inestable (ver abajo) |
| Tests (`tests/montecarlo.test.ts`) | el guiado acopla en la mesa sin aleatorizar; misma semilla, mismo episodio; la aleatorización cambia lo que dice; el informe tiene los fallos con su comando |

Lo aprendido:
- **El escalado con 8 entornos se queda en 2,9×** en este portátil (i7-13650HX: 6 núcleos de rendimiento y 8 de eficiencia). Hay dos causas, las dos medidas. Primera: el cálculo de Node por paso sube de 0,96 a 1,7 ms con 8 procesos a la vez, porque los procesos compiten y algunos caen en núcleos de eficiencia. Segunda: el paso vectorizado espera al entorno más lento, y Python añade ~0,2 ms por entorno en serie. Con 2 entornos ya sale 1,5×. Basta para entrenar (un millón de pasos en ~7 min), pero el criterio no se cumple. Mejoras posibles: varios entornos por proceso de Node o un protocolo binario.
- **PyTorch con todos los hilos** frena el entrenamiento: con una red tan pequeña, 2 hilos van mucho mejor (y no quitan CPU a la simulación).
- **La política aprendida gana al PD clásico** justo donde este falla: rumbos iniciales grandes y válvulas desiguales. Además gasta 9 veces menos Δv, porque no cotorrea las válvulas.
- **Limitación conocida de la escena orbital**: RK4 a 20 ms va bien para la dinámica de Hill, pero mal con contactos rígidos. Un choque rápido contra el objetivo hace que MuJoCo reinicie el estado. Los episodios lo detectan (por pasos, no por tiempo, que vuelve a 0) y lo cuentan como fallo.

## Hito 9 · Sensores por GPU: superado salvo los 30 Hz de la RGB-D en este portátil
- **Cámara RGB-D** de 640×480 a 30 Hz, con mapa de profundidad y ruido de profundidad dependiente de la distancia.
- **Lidar 3D** de 16 canales a 10 Hz (`PointCloud2`).
- **Segmentación** con etiquetas por objeto, para generar datos sintéticos etiquetados.
- Con WebGPU en el Worker y WebGL2 como respaldo, sin romper el RTF del hito 6. Cada sensor lleva su modelo de error y un test estadístico.

| Criterio | Objetivo |
|---|---|
| RGB-D a 30 Hz y lidar 3D a 10 Hz a la vez, diferencial | RTF 1,00 y tasas exactas en tiempo simulado |
| Profundidad frente a la geometría | error medio < 1 cm a 2 m sin ruido |
| Nodo ROS (`depth_image_proc`, RViz) | recibe y dibuja nube de puntos y profundidad |

### Resultado

Hecho (escena `diferencial_3d`: el diferencial con lidar 3D encima, cámara RGB-D delante y más objetos):
- **Cámara RGB-D** (`src/view/rgbd.ts`), en el Worker de la cámara con WebGL2: color (`rgba8`), profundidad a lo largo del eje óptico (render target de coma flotante de un canal) y segmentación (id del geom de MuJoCo + 1 por píxel), de la misma pose y el mismo instante. 640×480, pedida a 30 Hz de tiempo simulado con contrapresión: si la foto anterior no ha vuelto, se salta (y se cuenta).
- **Modelo de error de la profundidad** (`src/core/profundidad.ts`): σ = 1 mm + 2,5 mm·z² (del orden de una D435), 1 % de huecos, NaN fuera de 0,15–6 m y cuantización de 1 mm. La versión rápida usa tablas de normales precalculadas con la semilla (de 37 a 3 ms por foto).
- **Lidar 3D giratorio** (`Lidar3D` en `src/core/sensors.ts`): 16 canales de −15° a +15° y 360 columnas a 10 Hz, como un VLP-16. Barre en cada paso de física el sector que le toca (36° por paso), así reparte el coste y, como uno real, una vuelta con el robot en marcha sale algo deformada. Publica `/lidar3d/points` (`PointCloud2` con x, y, z y ring).
- **Por ROS**: `/rgbd/color/image_raw`, `/rgbd/depth/image_raw` (`32FC1`, m), `/rgbd/etiquetas` (`16UC1`), sus `camera_info` y `/lidar3d/points`, más los marcos `rgbd_link`, `rgbd_optical` y `lidar3d` en `/tf`. Las imágenes (~3 MB por foto) las publica el propio Worker de la cámara con su sesión de Zenoh, para no frenar la física.
- **Página**: panel RGB-D con vista de color, profundidad o segmentación; nube del lidar 3D en la vista 3D; `?ros=ws://…` conecta sola al puente.
- **Cambios respecto al plan**: el lidar 3D va en la CPU con `mj_multiRay`, no en la GPU. Es exacto, cuesta ~0,3 ms por paso repartido y funciona también sin interfaz (Node no tiene WebGL). WebGPU no ha hecho falta: WebGL2 basta.

| Prueba | Resultado |
|---|---|
| Profundidad renderizada frente a rayos de MuJoCo (sin ruido), rejilla de 32×24 píxeles | error medio **0,34 mm**, máx. 6,6 mm (641 píxeles) ✓ |
| Ruido de profundidad, 200 000 muestras a 0,5 · 2 · 4 m (directo y con tablas) | σ como el modelo (±5 %), sin sesgo, 1 % de huecos ✓ |
| Lidar 3D: paredes y suelo | la pared a < 6 cm (3σ + resolución) y el suelo a la altura del lidar (±1 cm) ✓ |
| Física con el lidar 3D | > 500 Hz ✓ |
| RTF con la RGB-D y el lidar 3D, Edge, 45 s | **1,000** ✓ (jitter p99 4,4 ms) |
| Fotos RGB-D por segundo, Edge, Intel UHD integrada, con la vista 3D | **8–15** ✗ (objetivo 30): cada foto cuesta 65–85 ms. Con la vista quieta (ventana tapada), 21 ms: daría para ~45 |
| ROS: `ros2 topic hz` | `/lidar3d/points` **10,001 Hz** ✓ · `/rgbd/depth/image_raw` 6,1 Hz |
| ROS: `depth_image_proc point_cloud_xyz_node` sobre la profundidad | publica la nube `/rgbd/points` a 6,4 Hz ✓ (RViz no se ha comprobado a ojo) |

Lo aprendido:
- **La GPU integrada es el límite.** Este portátil tiene una RTX 4070, pero Edge dibuja con la Intel UHD, y `powerPreference: 'high-performance'` no la cambia. Con la vista 3D y la cámara en la misma GPU, cada `readPixels` espera. Para los 30 Hz: en Windows, Configuración → Sistema → Pantalla → Gráficos → Microsoft Edge → «Alto rendimiento».
- **Las lecturas asíncronas** (`readRenderTargetPixelsAsync`) dejaban fotos pendientes amontonándose hasta congelar la página: con contrapresión y lectura síncrona, la tasa baja pero nada se acumula.
- **Las imágenes grandes no deben salir del Worker de física**: codificar y enviar 3 MB por foto lo frenaba (RTF de 0,3). Desde el Worker de la cámara, la física sigue a 1,000.
- **Una segunda sesión de Zenoh en otro Worker no aprendía los hashes de tipo**: se los pasa la de la física cada segundo.
- **WSL dejó de reenviar `localhost`** a mitad de sesión. La IP de WSL (`hostname -I`) funciona: `?ros=ws://<ip>:10000`.
- `depth_image_proc` se instala con `apt install ros-jazzy-depth-image-proc`.

## Hito 10 · Escenarios y ecosistema: superado
- **Varios robots** en la misma escena, cada uno con su espacio de nombres ROS: dos cazas, caza con objetivo activo, enjambre de diferenciales.
- **Mallas STL/glTF** en URDF y MJCF, e importación de mundos SDF sencillos.
- **Escenarios declarativos** (JSON): escena, semilla, fallos, duración y criterio de éxito. `npm run escenario` los ejecuta y la comprobación diaria de Atalaya también.
- **Grabación MCAP** para abrirla en Foxglove, además del CSV con la verdad.

| Criterio | Objetivo |
|---|---|
| Dos cazas acoplándose a la vez en órbita | ambos acoplan; topics separados por espacio de nombres |
| Brazo con mallas STL | se carga, colisiona y MoveIt lo planifica |
| Batería de escenarios en la comprobación diaria | todos en verde |
| MCAP | Foxglove lo abre con todos los topics |

### Resultado

Hecho:
- **Escenarios declarativos** (`escenarios/*.json`, `src/control/escenario.ts`): escena, semilla, aleatorización, fallos, controlador (el guiado de acople o mandos fijos en el tiempo), duración y criterio de éxito (acoplar todos los cazas, acabar cerca de un punto o una huella exacta). `npm run escenario` los ejecuta y `npm test` también: así entran en la comprobación diaria de Atalaya sin tocar `atalaya.toml`.
- **Varios robots**: el laboratorio RPO admite un prefijo (`a_caza`, `a_valvula_0`… en MuJoCo; `/a/caza/…` en ROS). Escena `orbita_dos`: una estación con dos puertos, un caza llega por detrás y otro por delante. `acoplar.py` usa topics relativos y se lanza una vez por caza con `__ns:=/a` y `__ns:=/b` (`ejecutar.cmd dos-cazas`).
- **Mallas** (`src/core/mallas.ts`): STL binario y ASCII y glTF binario (`.glb`, de «y arriba» a «z arriba»), incrustadas en el MJCF como mallas en línea: no hace falta el sistema de ficheros de WebAssembly. El conversor de URDF las acepta (`<mesh filename>`) y la vista las dibuja. Escena `brazo_mallas`: el brazo con todas sus colisiones como STL. `npm run urdf` escribe también `ejemplos/brazo/brazo_mallas.urdf` y sus STL, y MoveIt las usa con `DARSENA_URDF=brazo_mallas.urdf` (`ejecutar.cmd brazo-mallas`).
- **Mundos SDF sencillos** (`src/core/sdf.ts`): modelos estáticos y sueltos con cajas, cilindros, esferas, planos y mallas, con las poses compuestas. Sin articulaciones, plugins ni sensores: para robots, URDF.
- **MCAP** (`src/ros/mcap.ts`): todo lo que se publica, en CDR, con su esquema `ros2msg` (generado de los `.msg` de ROS 2 Jazzy: `src/tools/definiciones_ros.py` → `src/ros/definiciones.json`). Sin interfaz con `--mcap fichero.mcap` (también `--sin-ros`) y en la página con «Grabar MCAP». Las imágenes de la RGB-D (las publica el Worker de la cámara) no entran en la grabación de la página.
- **La URL del puente se busca sola**: si WSL deja de reenviar `localhost` (pasó en esta sesión), el modo sin interfaz, el servidor local y la página usan la IP de WSL.
- De paso: la cámara de la escena del brazo miraba al cielo (signo del cabeceo); ahora ve la mesa.

| Prueba | Resultado |
|---|---|
| `npm run escenario`: 7 escenarios (acople en la mesa, con el mundo aleatorizado y sin ToF; en Hill; en la órbita de verdad; dos cazas; diferencial en línea recta) | 7/7 ✓, cada uno en < 0,3 s |
| Dos cazas en la simulación (escenario) | acoplan los dos en 17 s ✓ |
| Dos cazas por ROS (`ejecutar.cmd dos-cazas`, `/a` y `/b`) | a: acoplado en 16,7 s · b: en 13,3 s ✓ |
| Brazo con mallas STL (`tests/mallas.test.ts`) | 10 geoms de malla; sigue sus consignas; choca con la mesa (contactos malla–mesa y no llega a la consigna) ✓ |
| `ejecutar.cmd brazo-mallas`: MoveIt con el URDF de mallas | las 5 fases del agarre ✓ |
| Mallas: STL binario y ASCII, `.glb` | ida y vuelta, vértices fundidos, ejes de glTF convertidos ✓ |
| Mundo SDF con suelo, mesa estática, pelota suelta y una malla | la pelota cae y queda sobre la mesa a 0,6 m ✓ |
| MCAP de 3 s del diferencial 3D, `ros2 bag info` | 7 topics, 1 129 mensajes, todos con su tipo ✓ |
| El mismo MCAP leído con `rosbag2_py` y descodificado con rclpy | los 1 129 mensajes se descodifican (también la nube del lidar 3D con x, y, z y ring) ✓. Foxglove no se ha abierto aquí: usa los mismos esquemas |

## Hito 11 · Gemelo y hardware en el lazo (cuando exista el robot de 04-robot-rpo): hecha la parte sin hardware
- **Modo espejo**: el estado del robot real (ArUco de la webcam, IMU) llega por Zenoh y se dibuja junto al simulado, con el error entre ambos.
- **Hardware en el lazo**: el firmware del ESP32 habla con Dársena con zenoh-pico y la misma `docs/api-rpo.md`. Las válvulas reales se sustituyen por las simuladas.
- **Ajuste de parámetros**: estimar empuje, masa y arrastre del aire a partir de grabaciones reales y volcarlos en la escena.

| Criterio | Objetivo |
|---|---|
| Mismo script en simulación y en el robot real | acopla en ambos sin cambios |
| Error de la simulación ajustada frente a lo real | documentado tras 10 s de deriva libre |

### Resultado: hecha la parte que no necesita el robot

El robot de 04-robot-rpo aún no existe (sin piezas ni firmware), así que el «robot real» es Dársena con un mundo aleatorizado (masa, empuje de cada válvula, arrastre, ruido y retardo de la cámara) que el ajuste no conoce. El código no distingue: lee los ensayos en el mismo formato que grabará la mesa real ([`api-rpo.md`](api-rpo.md#ensayos-para-el-gemelo)).

Hecho (`src/gemelo/`):
- **Ensayo de identificación** (`ensayo.ts`): pulsos de 0,3 s de cada par de válvulas (+x, −x, +y, −y), tres veces, con 1,5 s de deriva libre entre ellos y el rumbo sujeto por la rueda. **Ensayo de validación**: un pulso de 0,1 s y 10 s de deriva libre con la rueda parada, desde una esquina de la mesa.
- **Ajuste** (`ajuste.ts`): la aceleración de cada par (empuje / masa: sin medir fuerza no se separan) a partir del salto de velocidad en cada pulso. Se ajusta una recta a la posición antes y otra después, se pasa al marco del caza con el rumbo medido y se toma la mediana de los pulsos. El arrastre del aire solo se da si el ensayo lo permite: con derivas de 1,5 s y el arrastre de la mesa, no.
- **Volcado en la escena**: `npm run gemelo` escribe `bench/gemelo/parametros.json`, y `npm run headless -- --escena mesa_rpo --parametros bench/gemelo/parametros.json` simula con ellos.

| Prueba | Resultado |
|---|---|
| Aceleración de cada par frente a la verdadera, «robots» 7–10 | dentro del ±8 % (casi todas a ±3 %) ✓ |
| 10 s de deriva libre tras un pulso: error de la simulación nominal → ajustada | «robot» 8: 2,9 → **0,2 cm** · «robot» 10: 3,2 → **0,5 cm** · 7: 0,2 → 0,2 · 9: 1,1 → 0,8 ✓ |
| Tests (`tests/gemelo.test.ts`) | el ensayo tiene sus 12 pulsos y la cámara a 30 Hz; en dos «robots», ajuste a ±8 % y predicción a < 1 cm y mejor que la nominal ✓ |

Pendiente, hasta que exista el robot:
- **Modo espejo en vivo**: el robot real y el gemelo a la vez, con las mismas órdenes y el error en directo. Necesita el robot publicando la API, y un gemelo que no publique `/clock` ni pise sus topics (espacio de nombres `/gemelo`).
- **Hardware en el lazo**: firmware del ESP32 con zenoh-pico y la API de `api-rpo.md`, con las válvulas de Dársena en vez de las reales.
- **«Mismo script en simulación y en el robot real»**: `acoplar.py` ya funciona sin cambios en la mesa, en Hill y en la órbita de verdad; falta probarlo en la mesa real.

Lo aprendido:
- **Reproducir el ensayo de identificación entero no sirve para validar**: el robot tiene las válvulas de cada par desiguales y la rueda compensaba ese par; al reproducir sus órdenes en una simulación con válvulas iguales, el caza gira y se aparta. Por eso la validación es aparte: un pulso y deriva libre con la rueda parada.
- **Con la cámara cenital se identifica empuje/masa, no los dos por separado**: para la masa hace falta pesar el caza (fácil) o medir la fuerza.

## Orden y criterios comunes
Orden: 6 → 7 → 8 → 9 → 10 → 11. El 6 es la base de todos; el 7 y el 8 son los más cercanos al simulador RPO del trabajo.
- Cada hito sigue las reglas de este repo: física determinista, modelo de error y test estadístico por sensor, un ejemplo ROS 2 con `ejemplos\ejecutar.cmd`, rama y PR con la CI en verde.
- La comprobación diaria de Atalaya añade el RTF y el jitter del hito 6 a sus métricas.

---

# Goal 3 · Modelos reales, escenarios y paridad con el hardware (hitos 12–17)

Planteado el 2026-12-03. Objetivo: que Dársena sirva para proyectos de verdad sin tocar código al pasar al robot real. Eso pide tres cosas:
- **Modelos reales** (brazos tipo UR, robots móviles y cuadrúpedos comerciales, satélites y maquetas) que entren sin reescribirlos.
- **Escenarios** que se crean y gestionan desde la página, separados en robótica terrestre y espacio.
- **Sensores definidos por su hoja de datos**, que publiquen exactamente lo mismo que los drivers ROS reales.

**Licencias.** Solo modelos con licencia que permita usarlos: MuJoCo Menagerie (cada modelo trae la suya: BSD, Apache, MIT…), las descripciones oficiales de ROS de los fabricantes (`Universal_Robots_ROS2_Description`, BSD-3) y modelos de la NASA (dominio público). Cada modelo lleva en su ficha su origen, su licencia y su atribución. Los que no se puedan redistribuir se descargan en local la primera vez y no se suben al repo.

**Qué problemas de Gazebo ataca** (de los que más se repiten):
1. Robots que se caen o vibran por inercias mal puestas en el URDF.
2. Configurar a mano el puente ROS (`ros_gz_bridge`, ficheros YAML).
3. Plugins en C++ que hay que compilar para cada sensor o comportamiento.
4. Cambios de versión que rompen mundos y modelos (Classic → Ignition → Harmonic).
5. Arranques lentos y mundos que hay que reiniciar para cambiar algo.
6. Sensores que no se parecen al driver real: otros topics, marcos, codificaciones, QoS o tasas.
7. Falta de repetibilidad.

## Hito 12 · Biblioteca de modelos: hecho
- **Ficha de modelo** (`modelos/<nombre>/modelo.json`):
  - Origen, licencia y atribución.
  - Descripción del robot en MJCF, URDF, xacro o SDF.
  - Mallas (STL, OBJ, glTF).
  - Sensores montados: tipo de catálogo (hito 15) y site.
  - Actuadores e interfaz ROS: nombres de articulaciones, controladores, espacio de nombres.
  - Categoría: terrestre, aéreo, brazo o espacio.
- **Importadores**:
  - MJCF de MuJoCo Menagerie tal cual: es el formato nativo de MuJoCo y no pierde nada.
  - xacro: expansión en WSL con el `xacro` de ROS, o un subconjunto en TypeScript.
  - Mallas OBJ, además de STL y glTF.
  - Caché local de descargas.
- **Validador de modelos**, que corrige o avisa antes de simular:
  - Inercias imposibles: desigualdad triangular, masas nulas, ejes cambiados.
  - Mallas de colisión demasiado pesadas, que simplifica con su envolvente convexa.
  - Límites y esfuerzos ausentes, articulaciones sin amortiguamiento.
  - Escala equivocada (mm en vez de m).
- **Añadir un modelo**: arrastrar la carpeta o el URDF a la página, o `npm run modelo -- añadir <ruta|url>`. Sale su ficha y un escenario de prueba.

| Criterio | Objetivo |
|---|---|
| UR5e (Menagerie o la descripción oficial de UR) | carga, sus 6 articulaciones siguen consignas y su cinemática directa coincide con la publicada (< 1 mm) |
| Validador con un URDF de inercias rotas | lo detecta, lo corrige y el robot se queda quieto (en Gazebo «explotaría») |
| Modelo nuevo desde cero (URDF con mallas) | ficha, escenario y ejemplo en < 1 min, sin tocar código |

### Resultado
Hecho (`src/modelos/`, `modelos/`):
- **Ficha** `modelos/<id>/modelo.json`: origen (Menagerie fijado a un commit, o propio), licencia, atribución, formato, ficheros, cuerpo raíz, interfaz ROS (articulaciones en el orden del driver real, efector, marco base) y avisos del validador.
- **Escenas por composición**: cada modelo entra con `<attach>` de MuJoCo, con sus ficheros en el sistema de ficheros virtual. MJCF de Menagerie tal cual; URDF (y xacro expandido) y SDF, convertidos. Escena `modelo:<id>` en la página (selector «Biblioteca de modelos»), sin interfaz y en los tests.
- **`npm run modelo`**: `lista`, `descargar` (a `modelos/.cache/`, fuera del repo: los modelos de terceros no se copian), `añadir <ruta>` (URDF, xacro con el `xacro` de ROS en WSL, MJCF o SDF; rehace las rutas `package://`; escribe ficha y escenario de prueba) y `validar`.
- **Validador** (`validar.ts`): masas nulas, inercias no definidas positivas o que incumplen la desigualdad triangular, radios de giro < 1 mm, escala en milímetros y articulaciones sin límites, esfuerzo o amortiguamiento. Lo que no es físico se cambia por la inercia de una caja que envuelve las colisiones.
- **OBJ** además de STL y glTF.
- **Ejes de inercia cambiados y mallas pesadas** (añadido en el hito 17): si la colisión es claramente larga en un eje y el momento menor no está en él, se permutan los momentos. Las mallas de colisión de más de 5000 caras se chocan con su envolvente convexa de 64 vértices (`maxhullvert`) y se dibujan enteras: con 40 000 caras, compila en 301 ms en vez de 900 (`tests/validador.test.ts`).
- Ejemplo `ejemplos\ejecutar.cmd ur5e`: el UR5e con ros2_control (`joint_trajectory_controller` por topics), con los nombres de articulación del driver de UR.

| Prueba | Resultado |
|---|---|
| UR5e de Menagerie: consignas | 4 posturas, error < 0,01 rad en 3 s ✓ |
| UR5e: cinemática directa frente a la DH de Universal Robots | 0,47 mm de error máximo (alineando la base) ✓ |
| URDF con 4 eslabones de inercia rota | MuJoCo no lo compila; validado, compila y en 5 s la velocidad máxima es < 1e-3 ✓ |
| Modelo nuevo (URDF + STL con `package://`) | ficha, escenario y simulación en 30 ms, sin tocar código ✓ |
| `ejecutar.cmd ur5e` | dos trayectorias de ros2_control, código 0, error 0,2 mrad ✓ |

Lo aprendido:
- **Los OBJ de Menagerie llevan coordenadas de textura y MuJoCo duplica los vértices**: el UR5e pasa de 64 000 a 358 000 vértices, con 12 s de compilación (40 s en el navegador). Se pasan a STL al cargar si el modelo no usa texturas: 2 s.
- **Los brazos necesitan compensación de gravedad** (`gravcomp` en sus cuerpos), como hacen sus controladores reales: sin ella el servo de posición se queda 0,015 rad por debajo con el peso del brazo.
- **Al cargar en el Worker, el bucle tiene que ceder el turno**: si no, el `fetch` de los ficheros no avanza.

## Hito 13 · Catálogo de ejemplos realistas: hecho
Cada uno con su escenario, su ejemplo ROS 2 con `ejecutar.cmd` y su test:
- **Terrestres**:
  - **UR5e con MoveIt 2 y ros2_control**: coger y dejar piezas con una pinza Robotiq; mismos controladores que el driver real de UR.
  - **Robot móvil comercial** (tipo TurtleBot 4 o equivalente con licencia abierta) con Nav2 y SLAM en un almacén.
  - **Cuadrúpedo de Menagerie** (tipo Unitree Go2): de pie y caminando con una política o un controlador de ejemplo.
  - **Dron** (tipo Crazyflie): seguimiento de puntos de paso.
- **Espacio**:
  - **CubeSat 3U** con paneles desplegables (bisagras con muelle y topes), ruedas de reacción y magnetopares: detumbling y apuntado al Sol.
  - **Maqueta de estación** (modelo de la NASA o propio) con un caza que acopla en órbita real.
  - **Inspección de un satélite cooperativo**: órbita relativa alrededor del objetivo con la cámara de navegación.
  - **Brazo robótico en órbita** que captura un objetivo que flota libre: la base se mueve al mover el brazo (sin anclaje).
- **Mesa de aire**: el robot de 04-robot-rpo con la API real.

| Criterio | Objetivo |
|---|---|
| Cada ejemplo con `ejecutar.cmd <ejemplo>` | termina con éxito de un solo comando |
| UR5e: pick and place con MoveIt | 10 de 10 piezas |
| CubeSat: detumbling desde 10°/s | < 0,1°/s en 2 órbitas, solo con magnetopares |
| Brazo en órbita | el momento angular del conjunto se conserva (< 0,1 %) y la captura funciona |

### Resultado
Catálogo en [`ejemplos.md`](ejemplos.md): nueve ejemplos con escenario, `ejecutar.cmd` y test. Los cuatro terrestres son `ur5e-pick`, `turtlebot3`, `go2` y `crazyflie`. Los cuatro de espacio son `cubesat`, `servicio`, `estacion` e `inspeccion`. El de la mesa de aire es `acople`.

| Prueba | Resultado |
|---|---|
| Cada ejemplo con `ejecutar.cmd <ejemplo>` | los nueve terminan con éxito de un solo comando ✓ |
| UR5e: pick and place con MoveIt | 10 de 10 piezas en la caja, dos rondas seguidas (~50 s cada una) ✓; desde el hito 17, con la pieza adjunta a la pinza en la escena de planificación (`AttachedCollisionObject`): adjunta en 10 de 10 agarres y ninguna al final, 10 de 10 en la caja en tres rondas ✓ |
| CubeSat: detumbling desde 10°/s | 0,017°/s a las 2 órbitas solo con magnetopares, con el giróscopo real (sesgo de ±0,5°/s, estimado por TRIAD); por ROS, frenado en t = 6854 s y +z al Sol a 0,24° ✓ |
| Brazo en órbita | capturado en t = 44,7 s; momento angular del conjunto conservado al 0,0031 % (test) y 0,0008 % (ROS); el centro de masas no se mueve al mover el brazo ✓ |

Nuevo para los ejemplos:
- **Biblioteca**:
  - modelos compuestos (una pinza montada en el `attachment_site` de un brazo con `<attach>`);
  - modelos que son una escena (`incluir`, con `<include>`);
  - parches documentados a MJCF y URDF de terceros;
  - robots móviles URDF con ruedas de velocidad;
  - alias de articulación (el nombre del driver real);
  - postura inicial;
  - descargas de cualquier repositorio de GitHub con commit fijo (y sin la API, si la ficha ya tiene la lista).
- **Escenarios**: velocidades iniciales, zonas vigiladas (`/darsena/zona/<nombre>`), puntos de paso, integrador (RK4 en vuelo libre) y los criterios `giroMax`, `apuntadoSol`, `captura`, `enZona`, `puntosDePaso` e `inspeccion`.
- **Laboratorios**:
  - CubeSat: órbita, IGRF, Sol, magnetopares y sensor solar grueso por las corrientes de las caras;
  - servicio en órbita: servo cartesiano con `mj_jacSite`, pestillo con la pose relativa del instante y momento del conjunto con los sensores de subárbol;
  - autopiloto del Crazyflie (PID de posición con antisaturación y control geométrico en SO(3));
  - marcha del Go2;
  - impulso fino del caza (`/caza/impulso`).

Lo aprendido:
- **El sesgo de encendido de un giróscopo MEMS (±0,5°/s) es mayor que el giro al que hay que frenar un CubeSat (0,1°/s)**: sin estimarlo, el detumbling se queda en 0,35°/s. Con la actitud por TRIAD (Sol y campo frente a sus referencias a bordo) baja a 0,017°/s.
- **Con el Sol fuera del campo del sensor fino no hay apuntado**: hace falta el sensor grueso de todo el cielo, como en los CubeSat reales (las corrientes de las células).
- **En vuelo libre, el integrador decide la conservación**: con `implicitfast` el momento angular varía un 0,18 % en la captura; con RK4, un 0,003 %.
- **Una soldadura de MuJoCo sin `relpose` usa la pose relativa del modelo inicial**: al activarla arrastraría al cliente de golpe; hay que escribir en `eq_data` la del instante.
- **El `attach` de MuJoCo hereda el `compiler` por defecto (grados)**: el MJCF propio necesita `angle="radian"` o los topes de 1,57 se quedan en 1,57°.
- **En LEO una órbita de inspección no se cierra sola**: el arrastre diferencial y J2 la deforman en una vuelta (hasta 78 m); con una corrección cada 1/8 de órbita queda entre 1 y 3 m con 12 mm/s.
- **Los ejes del UR de ROS no son los de su DH**: `base_link` está girado 180° respecto a la base del controlador (la de la DH y la de Menagerie); sin tenerlo en cuenta el brazo va a las piezas simétricas.
- **Planificar con la IK sembrada en el estado actual y PTP evita los saltos de muñeca** que hacían chocar los dedos con el antebrazo con OMPL.
- **En lockstep, el `/clock` de la frontera puede llegar antes que las medidas de ese instante**: el controlador tiene que esperar a tenerlas.

Pendiente:
- ~~La marcha del Go2 iba en lazo abierto, a la mitad de la velocidad pedida~~: en el hito 17 pasa a lazo cerrado.
  - Un PI sobre la velocidad del cuerpo (vx, vy, ωz) corrige la velocidad pedida al patrón de pasos.
  - La cadera tiene en cuenta el desplazamiento del muslo: sin eso, al ir de lado un pie subía y el otro bajaba, y el cuerpo rodaba.
  - Se compensa el alabeo del cuerpo.

  Resultado (`tests/cuadrupedo.test.ts`): 0,403 m/s de los 0,4 pedidos, 0,600 rad/s de los 0,6 y 0,200 m/s de lado de los 0,2. Por ROS (`ejecutar.cmd go2`), 3,19 m en 8 s y 212° en 6 s.
- **Política entrenada del Go2** (hito 17):
  - Es una corrección residual sobre esa marcha: 12 ángulos de hasta ±0,2 rad, a 50 Hz.
  - Se entrenó con PPO (Stable-Baselines3) y la física de Dársena: `npm run build:gym-go2` y luego `ejemplos/rl/go2/entrenar.py`. Fueron 3 millones de pasos en 8 procesos, con mandos al azar, empujones y masa y fricción aleatorizadas.
  - Los pesos están en `modelos/go2/politica.json` y la ficha los carga. La red se ejecuta en TypeScript (`src/core/politica.ts`), con la misma observación que al entrenar.
  - Los pies del Go2 llevan ahora el perfil de contacto `patas`: con el contacto por defecto se hundían 11 mm.
  - Resultado (`tests/go2-politica.test.ts`): el error RMS de seguimiento con cinco mandos (adelante a 0,4 y 0,6 m/s, de lado, en curva y atrás) baja de 0,230 m/s con la marcha sola a 0,051 m/s con la política. Con empujones laterales de 0,15 s a 0,4 m/s, la marcha sola se cae a partir de 80 N y con la política aguanta 120 N (con 160 N se caen las dos). Por ROS (`ejecutar.cmd go2`), 3,23 m en 8 s y 202° en 6 s.
  - Al reentrenar salió un fallo: el servidor de entrenamiento creaba el Go2 desde la ficha, que ya cargaba la política anterior, y esta sobrescribía las acciones de PPO. Ahora el entorno de entrenamiento va sin la política de la ficha.
- ~~El dron usaba el estado verdadero~~: en el hito 17 vuela con un estimador de a bordo como el de su firmware (`src/core/estimador.ts`).
  - La IMU, a 500 Hz, integra la actitud y propaga posición y velocidad.
  - El Lighthouse corrige posición y velocidad a 100 Hz (σ = 5 mm, un Kalman por eje) y también la guiñada (σ = 1°).
  - La inclinación se corrige con la fuerza específica esperada para la aceleración estimada, porque en vuelo el acelerómetro no la da. Se estima el sesgo del giróscopo en los tres ejes.

  Resultado (`tests/dron.test.ts`): 6 de 6 puntos a menos de 10 cm de la posición verdadera. Error del estimador (RMS / máximo): posición 4,2 / 12 mm, inclinación 1,05 / 3,4°, guiñada 0,27 / 0,84°. `ejecutar.cmd crazyflie`: 6 puntos en 11,1 s, publicando en `/crazyflie/pose` la pose estimada, como crazyswarm2.

## Hito 14 · Gestor de escenarios: hecho
- **Escenario v2** (JSON):
  - **Mundo**: terrestre (gravedad, suelo y terreno, iluminación) o espacio (órbita, Sol, sin gravedad local).
  - **Modelos** de la biblioteca con su pose.
  - **Sensores extra**, **controladores**, **fallos programados** y **criterio de éxito**.
  - Lo que hoy está fijo en el código (`SCENES`) pasa a ser escenarios.
- **En la página**:
  - Biblioteca de escenarios por categoría: terrestre, espacio, mesa.
  - Crear uno nuevo desde una plantilla.
  - Colocar modelos y sensores arrastrándolos, y editar sus parámetros.
  - Guardar en disco (servidor local), duplicar y ejecutar.
  - Ver el criterio de éxito.
- **Recarga en caliente**: cambiar un escenario no obliga a reiniciar los nodos ROS; `/clock` y los topics siguen.
- **Validación** del esquema al guardar, con mensajes claros.

| Criterio | Objetivo |
|---|---|
| Crear desde la página un escenario con un UR5e, una mesa y una cámara | guardado, ejecutable y en `npm run escenario` sin escribir JSON a mano |
| Todas las escenas actuales | convertidas a escenarios v2, mismo resultado (misma huella) |
| Recarga en caliente con Nav2 en marcha | Nav2 no se cae |

### Resultado
Hecho (`src/escenarios/`, `src/view/gestor.ts`):
- **Escenario v2**:
  - un mundo terrestre (gravedad, suelo, objetos), espacio (sin gravedad ni suelo, luz del Sol) o una escena predefinida;
  - modelos de la biblioteca con su pose;
  - sensores del catálogo fijos en el mundo;
  - controlador, mandos y fallos;
  - duración y criterio de éxito, que es opcional (sin criterio basta con que corra).

  Los escenarios v1 siguen valiendo (se convierten). La validación da la ruta de cada error («modelos[1].pos: tres números»).
- **Las 11 escenas del código** son ahora escenarios de `escenarios/escena-*.json`. `SCENES` queda como el catálogo de mundos predefinidos.
- **Ángulos como en URDF**: roll, pitch y yaw sobre ejes fijos, pasados a cuaternión. El `euler` de MuJoCo es intrínseco y con yaw = π un pitch positivo miraba hacia arriba.
- **En la página** (con el servidor local):
  - biblioteca por categoría (terrestre, espacio, mesa) y plantillas (terrestre vacío, espacio vacío, UR5e en una mesa);
  - añadir modelos y sensores y **colocarlos con un clic en la vista**, encima de lo que se pinche (el UR5e sobre el tablero);
  - editar su pose;
  - guardar (validado también en el servidor), duplicar, **ejecutar la prueba sin interfaz** y ver si cumple el criterio.
- **Recarga en caliente**: la simulación nueva hereda el reloj (los sellos ya serializados se adelantan: cabecera, `/clock` y cada transformada de `/tf`), las articulaciones que se llaman igual (pose y velocidad), las consignas y la odometría. En la página se aplica al editar; sin interfaz, con `npm run headless -- --escenario x.json`, al guardar el fichero.
- Ejemplo `ejemplos\ejecutar.cmd nav2-recarga`: Nav2 navegando mientras se añade una mesa al escenario.

| Prueba | Resultado |
|---|---|
| Escenario con un UR5e, una mesa y una D435 creado desde la página (plantilla, «Añadir», clic en la vista, guardar) | `escenarios/ur5e-mesa-camara.json`; «Ejecutar prueba» y `npm run escenario`: cumple (quieto, velocidad final 2,5e-16); la D435 ve el brazo ✓ |
| Las 11 escenas convertidas a escenarios v2 | misma huella tras 300 pasos, las 11 ✓ |
| Recarga en caliente con Nav2 en marcha (6 rondas) | `/clock` nunca va hacia atrás (de 10,2 s sigue hasta 35,2 s); `bt_navigator`, `controller_server` y `planner_server` siguen vivos ✓ |
| Traspaso de estado (test) | pose, velocidad y odometría idénticas; los sellos siguen el reloj de antes ✓ |

**Editor de escenarios** (hito 17, sustituye al gestor de una sola columna; `src/view/editor.ts`):
- **Barra arriba:** abrir, nuevo desde plantilla, copiar, guardar, probar, mover y girar, deshacer y rehacer, «en caliente».
- **Izquierda:** el árbol de la escena (modelos, sensores, objetos), con buscador y la biblioteca para arrastrar a la vista.
- **Derecha:** las propiedades de lo seleccionado, o las del escenario.
- **Abajo:** la simulación en pestañas plegables (cámaras, tiempo, depuración, fallos, datos, ROS 2).
- **En la vista:** clic para seleccionar y manipulador 3D para mover y girar. El worker dice a qué elemento pertenece cada geom (`src/escenarios/elementos.ts`).
- **Atajos:** `M`/`G` mover y girar, `C` centrar, `Supr` borrar, `Ctrl+D` duplicar, `Ctrl+Z`/`Ctrl+Y` deshacer y rehacer, `Ctrl+S` guardar.

Probado en el navegador:
- Clic en la mesa: queda seleccionada, con recuadro y manipulador.
- Arrastrar la flecha x: la mesa pasa a x = 1,44 m y las piezas caen al suelo. `Ctrl+Z` la devuelve.
- Añadir una caja desde la biblioteca, duplicarla y soltar una D435 en la vista.
- Test (`tests/elementos.test.ts`): en el pick and place, cada modelo, el sensor y los 15 objetos tienen sus geoms; solo el suelo queda sin elemento.

Añadido antes en el hito 17 (probado en el navegador):
- **Colocar arrastrando**: con «colocar», un clic deja el elemento encima de lo que se pinche (para subir un brazo a una mesa), y arrastrar lo mueve en el plano de su base, con un aro bajo el puntero. Mayúsculas + arrastrar mueve lo más cercano en 3D a donde se pinche: el UR5e se mueve sobre la mesa (sigue a 0,75 m) y la mesa no se toca.
- **Objetos del mundo editables**: caja, esfera, cilindro o cápsula; medidas, masa (vacía: fijo) y pose; añadir, colocar y quitar.
- **Modelos nuevos soltándolos en la vista**: su carpeta, o su URDF, xacro, SDF o MJCF con las mallas. El servidor los añade a la biblioteca (`POST /api/modelos/anadir`, el mismo `añadir` que `npm run modelo`, con el validador) y, si hay un escenario abierto, entran donde se soltaron. Con un URDF de dos eslabones, el validador corrige la inercia rota del dedo y lo avisa en la página.

Arreglado de paso:
- **El ejemplo de Nav2 salía con código 129**: `lanzar.sh` hace `kill 0` al salir y mataba también al script que lo lanzó. Ahora va en su propio grupo de procesos (`setsid`).
- **Quedaban nodos de Nav2 y SLAM vivos** de una ronda para la siguiente, y dos Nav2 a la vez se pisan el mapa. Ahora se limpian al empezar y al acabar (SIGTERM, espera y SIGKILL).

Pendiente para el hito 17:
- **Nav2 no siempre llega a (2,2; 1,5)**: en unas 9 rondas, con recarga y sin ella, falla 1 de cada 3 (el planificador no encuentra camino desde unos 0,6 m del origen); cuando llega, tarda de 13 a 72 s (en el goal 2, 11 s).
- ~~Colocar arrastrando y editar los objetos primitivos del mundo desde la página~~: hecho en el hito 17 (ver abajo).

## Hito 15 · Sensores por hoja de datos: hecho
- **Catálogo de sensores** (`sensores/*.json`), con los parámetros de su hoja de datos. El sensor genérico de cada tipo lee esos parámetros; no hace falta código por modelo.
  - **IMU**: BMI088 e ICM-42688, con densidad de ruido, inestabilidad del sesgo, escala y desalineación.
  - **Lidar**: VLP-16, Ouster OS1-64 y RPLIDAR A2, con canales, alcance, precisión, intensidad, retorno doble y huecos.
  - **Cámaras**: RealSense D435/D455 y ZED 2, con intrínsecos, distorsión, ruido de profundidad, exposición y rolling shutter.
  - **GNSS**: u-blox F9P (RTK y sin RTK).
  - **Fuerza/par**: ATI Mini45.
  - **Espacio**: star trackers, sensores solares y magnetómetros de cubesat comerciales.
  - **Codificadores**: resolución y cuantización.
- **Mismo contrato que el driver real**: cada sensor del catálogo publica los mismos topics, tipos de mensaje, `frame_id`, codificaciones, QoS y tasas que su driver ROS oficial (`realsense2_camera`, `velodyne`/`ouster-ros`, `ublox_dgnss`…). Cambiar de simulación a robot es cambiar de launch, no de código.
- **Pruebas automáticas por sensor**: la estadística del ruido frente a la hoja de datos (varianza de Allan en las IMU) y el contrato frente a una grabación del driver real cuando la haya.

| Criterio | Objetivo |
|---|---|
| Varianza de Allan de la IMU simulada | ARW y la inestabilidad del sesgo, los de la hoja de datos (±10 %) |
| Contrato de la D435 simulada frente a `realsense2_camera` | mismos topics, tipos, marcos y codificaciones (comprobado con un fichero de contrato) |
| Sensor nuevo de un tipo existente | solo un JSON, sin código |

### Resultado
Hecho (`src/sensores/`, `sensores/`, `contratos/`):
- **Catálogo** de 15 sensores en `sensores/*.json`:
  - IMU: BMI088 e ICM-42688-P.
  - Lidar: VLP-16, OS1-64 (con su IMU interna) y RPLIDAR A2.
  - RGB-D: D435, D455 y ZED 2.
  - GNSS: ZED-F9P, sin correcciones y con RTK.
  - Fuerza/par: ATI Mini45.
  - Espacio: star tracker BCT NST, sensor solar NFSS-411 y magnetómetro RM3100.
  - Codificador: AS5047P.

  Cada ficha lleva los parámetros en las unidades de su hoja, su fuente, la lista de **estimados** (lo que la hoja no da) y de **no modelado** (rolling shutter, intensidad, doble retorno…), y el contrato ROS de su driver.
- **Modelos de error genéricos** leídos de la ficha (`catalogo.ts`):
  - IMU: escala y desalineación, que se sortean una vez por unidad.
  - Inestabilidad del sesgo: ruido de parpadeo aproximado con 5 Gauss-Markov en dos décadas, más un paseo que hace subir la curva, calibrado para que el mínimo de Allan sea el de la hoja.
  - GNSS: σ a partir del CEP, con parte correlada.
  - Lidar 2D: error proporcional a la distancia.
  - Codificador: linealidad, ruido y cuantización.
- **Sensores montados por la ficha del modelo** (`"sensores": [{ "tipo": "os1_64", "site": "os1" }]`): se añaden los sensores de MuJoCo necesarios y cada uno publica en los topics, tipos, marcos y QoS de su driver (`montaje.ts`). Ejemplo: `modelos/mastil_sensores`.
- **Las escenas usan el catálogo**:
  - la RGB-D de `diferencial_3d` es una D435 con el contrato de `realsense2_camera`: `rgb8`, profundidad `16UC1` en mm y `/tf_static`;
  - su lidar 3D es una VLP-16 con las 1800 columnas reales, que publica en `/velodyne_points`;
  - los sensores de actitud del caza son el NST, el NFSS-411 y el RM3100.
- **Contratos de drivers** (`contratos/*.json`) y dos comprobadores, uno estático (`contrato.ts`, en la CI) y otro en el grafo ROS (`ejemplos/contrato/comprobar.py`: tipo, `frame_id`, codificación, QoS y tasa).
- **QoS por topic** en el puente: los que el driver publica con la QoS de datos de sensor se anuncian best effort.
- Ejemplo `ejemplos\ejecutar.cmd sensores`.

| Prueba | Resultado |
|---|---|
| Allan BMI088 (3 ejes, 1000 h; ARW a 0,1 s) | giro 0,841 °/√h (hoja 0,840) e inestabilidad 2,00 °/h (2); acel 175,2 µg/√Hz (175) y 39,9 µg (40) ✓ |
| Allan ICM-42688-P | giro 0,168 °/√h (0,168) y 2,99 °/h (3); acel 70,1 µg/√Hz (70) y 30,0 µg (30) ✓ |
| Contrato de la D435 frente a `realsense2_camera` | estático (CI) y en ROS desde el navegador: los 5 topics obligatorios con su tipo, marco y codificación ✓; no se publican `metadata` ni `extrinsics` (tipos de `realsense2_camera_msgs`) |
| `ejecutar.cmd sensores` (OS1-64 y F9P frente a `ouster-ros` y `ublox_dgnss`) | topics, tipos, marcos y QoS de datos de sensor; 10 Hz de nube y 100 Hz de IMU ✓ |
| VLP-16 en ROS frente a `velodyne` | `/velodyne_points` en `velodyne` a 10 Hz ✓ |
| Sensor nuevo de un tipo existente | un JSON (una IMU inventada) y su Allan sale como dice ✓ |
| Codificador AS5047P y star tracker NST | paso de 2π/2¹⁴, desviación a ±2 %; σ de 6″ y 40″ a ±3 % ✓ |
| Coste | mástil (OS1-64 de 512 × 64, dos IMU, GNSS) a 9,4× tiempo real; `diferencial_3d` con la VLP-16 completa, a 8,5× |

Pendiente:
- Las fuentes del contrato son la documentación y el código de cada driver, no una grabación de un sensor real. `comprobar.py` sirve tal cual con el sensor real cuando lo haya.
- ~~RPLIDAR A2 y ZED 2 sin comprobar en su driver~~ y ~~lo no modelado~~: hecho en el hito 17.
  - **Fichas comprobadas en el código del driver.**
    - RPLIDAR A2 (`rplidar_ros`, rama ros2): `/scan` en `laser` con el launch del A2. La QoS es fiable (`KeepLast(10)`), no la de datos de sensor que ponía la ficha.
    - ZED 2 (`zed-ros2-wrapper`, master): los topics han cambiado a `/zed/zed_node/rgb/color/rect/image` (BGRA8) y `/zed/zed_node/depth/depth_registered` (32FC1), en `zed_left_camera_frame_optical`. La IMU va en `/zed/zed_node/imu/data`, en `zed_imu_link` y a 100 Hz.
    - El `camera_info` del color, confirmado después en su código: hay dos, `…/rect/image/camera_info` y `…/rect/camera_info`.
  - **Intensidad de los lidar (2D y 3D):** I = 255·ρ·(r_ref/r)², con un 5 % de ruido, entera; ρ es la luminancia del color del geom. Va en el `intensity` del PointCloud2 (como el driver de Velodyne) y en las `intensities` del LaserScan.
  - **Retornos de los lidar 3D:** el más fuerte (por defecto), el último o los dos. Con «último» o «doble» se lanzan tres sub-rayos dentro de la divergencia del haz, y en un borde salen dos ecos.
  - **Sensor de color de las cámaras** (`src/core/camaraColor.ts`): ruido de disparo y de lectura en electrones, saturación, autoexposición (tiempo y luego ganancia), rolling shutter y desenfoque de movimiento con la velocidad angular de la cámara. En la RGB-D va en la GPU: el mismo modelo en un shader, con la autoexposición sobre la imagen leída. En la CPU no cabía: la RGB-D bajaba a 24 Hz.
  - **IMU interna de la ZED 2** (con su propio ruido, de su ficha).
  - Después, en el mismo hito:
    - **La intensidad depende del ángulo de incidencia** (superficie lambertiana, |cos θ|), con la normal que da `mj_multiRay`.
    - **Estéreo activo de la D435** (`mascaraEstereo` en `profundidad.ts` y su shader en la RGB-D):
      - Sombras de la línea base (50 mm): lo que el imager derecho no ve queda sin medida.
      - Textura: la de la superficie más la del proyector IR, que cae con 1/z². Una pared lisa se mide entera dentro del alcance del proyector y se pierde sin él.
    - **Barómetro (ISA) y magnetómetro (campo terrestre) de la ZED 2**, sin publicar por defecto, como su driver.
    - **Los dos `camera_info` del color de la ZED 2**, comprobados en su código: `…/rect/image/camera_info` y el de `image_transport`, `…/rect/camera_info`.
  - Y, al final:
    - **OS1:** reflectividad calibrada (255·ρ, sin depender de la distancia) y luz ambiente (ρ·nivel, con ruido de Poisson). El PointCloud2 lleva además `reflectivity`, `ambient` y `range`, como ouster-ros.
    - **ZED 2:** temperaturas de la IMU y de las dos cámaras. Suben hasta su régimen con su constante de tiempo y no se publican por defecto, como en su driver.
  - Sigue sin modelar: las imágenes por canal del OS1 (`signal_image`, `reflec_image`, `nearir_image`, `range_image`).

| Prueba (hito 17) | Resultado |
|---|---|
| Intensidad (`tests/lidar-intensidad.test.ts`) | blanco a 4 m: 65,0 (esperado 63,8); gris (ρ = 0,2): 13,1 (12,8); blanco a 8 m: 15,8 (15,9) ✓ |
| Doble retorno en el borde de una caja a 3 m sobre una pared a 6 m | 35 haces con dos ecos, a más de 0,3 m entre sí; en modo «fuerte», uno por haz ✓ |
| Ruido del color (`tests/camara-color.test.ts`) | varianza frente a e + σ_r² a ±3 % en tres niveles ✓ |
| Autoexposición con una escena oscura | brillo 0,450 (objetivo 0,45): exposición al máximo (33,3 ms) y ganancia 3,8 ✓ |
| Rolling shutter: barra vertical con la cámara girando a 2 rad/s | −0,0600 px/fila (esperado −fx·ω·t_línea = −0,0600); con obturador global, 0 ✓ |
| Desenfoque de 10 px de trazo | rampa del 10 al 90 % de 8–9 px ✓ |
| IMU de la ZED 2: Allan | 0,4206 °/√h (ficha 0,420) y 9,98 °/h (10); 160,5 µg/√Hz (160) y 80,3 µg (80) ✓ |
| ZED 2 montada en un escenario | `/zed/zed_node/imu/data` en `zed_imu_link` a 100 Hz ✓ |
| RGB-D con el sensor de color, en la RTX 4070 (`?medir=rgbd`, `diferencial_3d`) | 30 Hz, 15,2 ms por foto (sin el sensor: 30 Hz y 14,7 ms); brillo medio 0,445 con la autoexposición (objetivo 0,45) ✓ |
| Intensidad con la incidencia: pared a 60° frente a pared de frente | razón 0,516 (cos 60° = 0,5) ✓ |
| Sombra de la línea base: caja a 1 m sobre pared a 3 m (`tests/estereo.test.ts`) | 11 px a la izquierda de la caja (esperado fx·b·(1 − 1/3) = 11,2) ✓ |
| Proyector frente a una pared lisa | a 2 m: 100 % medida con proyector, 0 % sin él; a 6 m: 45,0 % (esperado (4/6)² = 44,4 %) ✓ |
| RGB-D con sensor de color y estéreo activo, en la RTX 4070 | 30 Hz (30 fotos saltadas de unas 750); error de profundidad igual (0,38 mm de media) ✓ |
| Barómetro (`tests/ambientales.test.ts`) | media a 150 m: 99 535,9 Pa (ISA 99 536,0); σ 10,01 Pa (ficha 10) ✓ |
| Magnetómetro | 46,99 µT (47), inclinación 61,00° (61), σ 0,297 µT (0,3); al girar 90°, el norte pasa a −x ✓ |
| ZED 2 con «publicar» | `/zed/zed_node/atm_press` a 25 Hz y `/zed/zed_node/imu/mag` a 50 Hz; sin él, solo la IMU ✓ |
| OS1: reflectividad y luz ambiente (`tests/lidar-intensidad.test.ts`) | blanco 252,9 a 4 m y 253,2 a 8 m; gris 51,0 (255·0,2 = 51); ambiente 398,1 con varianza 393,4 (Poisson: 400) ✓ |
| Temperaturas de la ZED 2 (`tests/ambientales.test.ts`) | 32,58 °C a τ (esperado 32,59), σ 0,050 °C; con «publicar», los tres topics a 10 Hz ✓ |

Lo aprendido:
- **Un solo Gauss-Markov no da el suelo de Allan**: su joroba se suma al ruido blanco y la curva sigue bajando, así que el «mínimo» acaba en el extremo del barrido. Hace falta ruido de parpadeo (varios Gauss-Markov) y algo que suba después.
- **Medir la inestabilidad de una IMU buena pide registros muy largos**: el suelo de la BMI088 está en ~10⁴ s, y con 200 h un eje sale ±15 %. Para medirla a ±1 % hacen falta 1000 h y promediar los 3 ejes. El ARW se lee donde domina el blanco (0,1 s), no a 1 s.
- **El puente aprende los hashes de tipo del grafo**: un comprobador que solo se suscribe tras ver el topic no lo ve nunca si el tipo es nuevo. Hay que suscribirse primero con el tipo del contrato.

## Hito 16 · Paridad simulación–real: hecho
- **Comprobador de contrato**: compara el grafo ROS de la simulación con el del robot real, o con un fichero de contrato (topics, tipos, marcos, tasas, QoS, `use_sim_time`), y dice qué cambia.
- **Hardware de ros2_control propio** (`darsena_hardware`, C++ pequeño): Dársena aparece como un sistema de ros2_control, igual que el driver de UR o un robot real, en lugar de `topic_based_ros2_control`. Los mismos ficheros de controladores valen para los dos.
- **Perfiles sim/real** en los launch de ejemplo: un solo argumento `entorno:=sim|real`.
- **Imperfecciones del hardware real**, configurables: latencia y jitter de los buses, pérdida de mensajes, saturación de motores, holguras y zonas muertas.

| Criterio | Objetivo |
|---|---|
| Ejemplo del UR5e | el mismo launch con `entorno:=sim` y, sin cambios de código, contra el URSim oficial de UR en Docker (si está disponible) |
| Comprobador con el contrato de la D435 y el VLP-16 | sin diferencias |

### Resultado
Hecho:
- **`darsena_hardware`** (`ros2/darsena_hardware`, C++): un `SystemInterface` de ros2_control con la API nueva de Jazzy.
  - Lee el estado de Dársena (`/joint_states`) y le manda las consignas (`/joint_commands`) con el sello del ciclo, en tiempo simulado.
  - Tiene interfaces de posición, velocidad y esfuerzo, y una espera opcional del estado en cada `read()` (lockstep).
  - Sustituye a `topic_based_ros2_control` en los ejemplos `control`, `ur5e`, `ur5e-pick` y `ur5e-mover`.
- **Perfiles `entorno:=sim|real`**:
  - En el UR5e, el mismo xacro y el mismo launch: `sim` usa `darsena_hardware`; `real` usa el hardware de `ur_robot_driver` (con `robot_ip` y modo headless) y el de `robotiq_description` (pinza real o simulada).
  - Los controladores, la configuración de MoveIt (`ur_moveit_config`) y los scripts (`pick_place.py`, `mover.py`) son los mismos.
  - En Nav2, `lanzar.sh <vehículo> sim|real` (el reloj).
- **Comprobador de paridad**:
  - `capturar.py` saca un contrato de un grafo ROS en marcha: topics, tipos, `frame_id`, codificaciones, tasa por los sellos (en tiempo simulado en Dársena), QoS y `use_sim_time` de los nodos.
  - `comprobar.py` compara el grafo vivo, o una captura (`--captura`, sin ROS), con contratos o con otra captura, y lista qué cambia (tipo, marco, codificación, tasa ±20 %, QoS, `use_sim_time`).
- **Imperfecciones del hardware** (`src/core/imperfecciones.ts`, campo `imperfecciones` del escenario, deterministas con la semilla): latencia y jitter del bus, pérdida de mensajes, saturación de velocidad, zona muerta y holgura, sobre los mandos de ROS.
- **La RGB-D en la GPU dedicada**: el servidor local abre Edge con `--force_high_performance_gpu` y un perfil propio (`--gpu-integrada` para no forzarla).

| Prueba | Resultado |
|---|---|
| UR5e con `entorno:=sim` (`darsena_hardware`) | pick and place 10 de 10 en 4 rondas seguidas; `mover.py`, 4 posturas con OMPL y PTP a < 1 mrad ✓ |
| El mismo launch y `mover.py --real` contra el URSim oficial, encendido y con los frenos sueltos (`ejecutar.cmd ursim`) | MoveIt mueve el UR5e por las 4 posturas (OMPL y PTP de Pilz): códigos 1 y error de 0,0008, 0,0000, 0,0010 y 0,0000 rad ✓ |
| El mismo launch con `entorno:=real` contra el URSim oficial (`ejecutar.cmd ursim-conexion`) | `ur_robot_driver` conecta por RTDE: `/joint_states` del URSim a 502 Hz, con su postura de fábrica; `joint_state_broadcaster`, `scaled_joint_trajectory_controller` y `robotiq_gripper_controller` activos; MoveIt planifica las 4 posturas de `mover.py` (OMPL y PTP) ✓ |
| Comprobador con la D435 y la VLP-16 (en vivo, con tasas) | sin diferencias: la D435 a 28,5 Hz (contrato: 30 ± 20 %), con su tipo, marco y codificación; la VLP-16 a 10,0 Hz ✓ |
| Captura de la simulación frente a `ouster-ros` y `ublox_dgnss` (`ejecutar.cmd paridad`) | sin diferencias ✓ |
| Imperfecciones (tests) | latencia de 50 ms al paso; pérdidas del 30 ± 3 %; holgura, zona muerta y saturación exactas; sin ellas, la misma huella ✓ |
| RGB-D en la RTX 4070 frente a la Intel UHD | 30 Hz (12,5 ms por foto) frente a 9 Hz (85 ms) ✓ |

**URSim**: la imagen oficial es `universalrobots/ursim_e-series` (3,25 GB, en WSL).
- `ejecutar.cmd ursim-conexion` la arranca sin encender el robot. Lanza el mismo launch con `entorno:=real robot_ip:=127.0.0.1` y ejecuta `mover.py --real --solo-planificar`, que planifica sin ejecutar.
- `ejecutar.cmd ursim` lo enciende y suelta sus frenos por el dashboard (espera a IDLE y a RUNNING), lanza el mismo launch y ejecuta `mover.py --real`. El brazo recorre las cuatro posturas.

Esta prueba sacó un fallo del perfil `real`: con la pinza simulada, el `ros2_control` de `robotiq_description` (Jazzy) declara mando en las articulaciones mimic, y el `controller_manager` no arrancaba (*Activated mimic joints cannot have command interfaces*). Ahora la pinza simulada usa un `mock_components/GenericSystem` propio con mando solo en `robotiq_85_left_knuckle_joint`. El `ros2_control` de Robotiq queda solo para la pinza real.

Lo aprendido:
- **El navegador de un portátil con dos GPU elige la integrada** aunque WebGL pida `high-performance`: la RGB-D va a un tercio. Una instancia propia con `--force_high_performance_gpu` lo resuelve sin tocar la configuración del sistema.
- **Con los dedos del URDF de ROS más anchos que los de la pinza simulada**, un roce en la escena de planificación deja el brazo en un estado de partida en colisión y MoveIt ya no planifica nada: hace falta un margen en la escena (la mesa y la caja, algo más bajas), como con un robot real.
- **Soltar las piezas desde arriba en el centro de la caja** las hace rebotar y salir: cada una en su hueco, bajando en línea recta.

## Hito 17 · Lo que suele fallar en Gazebo: hecho
- **Arranque**: escena con un UR5e y una cámara en < 2 s; ningún plugin que compilar.
- **Estabilidad de contactos**: ajustes por tipo de contacto (agarre, ruedas, patas) y detección de penetraciones o energía que crece, con aviso.
- **Puente automático**: sin ficheros de puente; los topics, sus tipos y sus QoS salen de las fichas de modelos y sensores.
- **Depuración**: vista de marcos TF, centros de masa, inercias, contactos y fuerzas; pausa y paso a paso desde ROS (servicios `/darsena/pausa`, `/darsena/paso`).
- **Deudas del goal 2**: la RGB-D a 30 Hz en la GPU dedicada y el modo espejo en vivo. El hardware en el lazo con el robot de 04 queda fuera: Dársena es el simulador, no los proyectos de hardware.

| Criterio | Objetivo |
|---|---|
| Arranque del escenario UR5e + cámara | < 2 s hasta el primer `/joint_states` |
| Pinza Robotiq cogiendo una pieza 60 s | sin vibración (< 1 mm) ni penetración visible |
| Servicios de pausa y paso desde ROS | funcionan con MoveIt y Nav2 en marcha |

### Resultado
Hecho:
- **Arranque**: `Sim.fromXml` escribe los ficheros en el sistema de ficheros de Emscripten, que es mucho más rápido que el VFS de MuJoCo con mallas grandes. Además guarda el modelo compilado (MJB) por su huella SHA-256, en `modelos/.cache/compilados/` en Node y en Cache Storage en el navegador.
- **Contactos por tipo** (`src/core/contactos.ts`, campo `contactos` de la ficha): hay tres perfiles, `agarre`, `ruedas` y `patas`, con `solref`, `solimp`, fricción, `condim` y prioridad. La ficha del UR5e con la Robotiq usa el de agarre en las almohadillas y la palma, con fricción de goma (μ = 1), porque con prioridad manda la fricción de la pinza. Al principio iba también en el mecanismo de los dedos: retenía alguna pieza al soltarla, y el pick and place bajó a 9 de 10.
- **Tope delantero del robot diferencial**: los cabeceos de hasta 12° hacían que el lidar viera el suelo, y Nav2 fallaba 1 de cada 3 veces.
- **Vigilante** (`src/core/vigilante.ts`): avisa en `/darsena/avisos` (y en la consola), con los cuerpos y el instante, de tres cosas:
  - penetraciones de más de 5 mm;
  - energía cinética que, ya por encima de 0,01 J, se duplica en cada una de cinco revisiones seguidas (0,5 s) y pasa de 1 J. Antes bastaba ×3 en tres revisiones, y saltaba al echar a andar el Go2 desde parado;
  - divergencias: estados no finitos, o MuJoCo reiniciando los datos (avisos `BADQPOS`, `BADQVEL` o `BADQACC`).

  La primera versión (energía ×10 en 0,1 s) avisaba sin motivo cuando el UR5e se movía por orden y cuando el cuadrúpedo se levantaba. Un balance con el trabajo de los actuadores tampoco sirve: el amortiguamiento de los servos de Menagerie se integra de forma implícita, y la fuerza publicada no es la aplicada.
- **Servicios ROS** (`src/ros/servicios.ts`):
  - `/darsena/pausa` (`std_srvs/SetBool`) y `/darsena/paso` (`std_srvs/Trigger`) son queryables de rmw_zenoh, con los hashes de tipo de Jazzy.
  - Funcionan en la página y sin interfaz.
  - El ejemplo `ejemplos/servicios/pausa_paso.py` pausa, avanza 50 pasos y reanuda.
- **Autodescripción ROS** (`SimRunner.autodescripcion()`, `npm run modelo -- describir <escena>`):
  - Genera el contrato de lo que publica la escena: topics, tipos, `frame_id`, QoS, tasas, marcos y servicios.
  - Sale de las fichas de sensores y modelos, sin ficheros de puente.
  - `comprobar.py` lo comprueba contra el grafo vivo; ahora también mide la tasa de `/clock`.
- **Capas de depuración** en la página:
  - Marcos de los cuerpos, centros de masa (de cada cuerpo y del conjunto), cajas de inercia equivalentes, y contactos con su fuerza normal.
  - Se calculan en el Worker (`src/core/depuracion.ts`) y se dibujan con Three.js (`src/view/depuracion.ts`).

| Prueba | Resultado |
|---|---|
| Arranque del UR5e con la Robotiq y su cámara (`headless`) | primer `/joint_states` a 761–1003 ms del arranque del proceso (antes, 2,6 s) ✓ |
| Robotiq sujetando una pieza de 80 g 60 s tras subirla 16 cm (`tests/agarre.test.ts`) | se mueve 0,029 mm pico a pico y penetra 0,069 mm como mucho ✓; con los contactos por defecto, 7,7 mm de penetración (el mecanismo de los dedos y la palma) |
| `ejecutar.cmd pausa-nav2` | `/clock` se para; 50 pasos lo avanzan 100,0 ms; al reanudar Nav2 llega a la meta (SUCCEEDED) ✓ |
| `ejecutar.cmd pausa-moveit` | lo mismo, con MoveIt planificando y moviendo el UR5e en las cuatro posturas ✓ |
| Nav2 del robot diferencial con el tope delantero | 3 de 3 SUCCEEDED en unos 11 s (antes, 1 de 3 fallaba) ✓ |
| Vigilante (tests) | sin avisos en las escenas diferencial, brazo, mesa RPO y cuadrúpedo, ni con el UR5e moviéndose por orden; avisa de una caja hundida en un suelo blando, de un muelle que diverge y de un controlador desbocado (a los 0,5 s) ✓ |
| Autodescripción frente a lo publicado (tests: TurtleBot3, Go2, UR5e, diferencial y, con la API RPO, mesa, órbita de verdad y dos cazas) | sin diferencias de topic, tipo ni marco; tasas a ±10 %; ningún topic de sensor sin describir ✓ |
| `ejecutar.cmd autodescripcion` (en vivo) | los 5 topics obligatorios con su tipo, marco, tasa (50, 100, 30, 30 y 5 Hz) y QoS ✓ |
| Capas de depuración (test) | la caja de inercia de una caja maciza es la propia caja; las fuerzas normales de una caja y una bola en reposo suman su peso (49,050 N) ✓ |

**Modo espejo en vivo** (deuda del hito 11; `src/gemelo/espejo.ts`, `espejoRos.ts`, `ejecutar.cmd espejo`):
- Un gemelo de la mesa en otro proceso sigue al robot en `/gemelo/caza/pose_cenital` y `/gemelo/error`, sin publicar `/clock` ni pisar nada del robot.
- Usa la telemetría `/caza/actuadores`, nueva en `api-rpo.md`: lo que el caza aplicó y cuándo. Si no la hay, usa las órdenes. Avanza con los sellos de la cámara del robot.
- Cada 2 s se reancla a lo medido: posición y rumbo medidos, y la velocidad del gemelo corregida con lo que se apartó en la ventana. También se reancla al acoplar. Así el error mide cómo predice el gemelo.
- Mientras no exista el robot de 04, el robot es Dársena con un mundo aleatorizado (`--robot-simulado 8`), como en el hito 11.
- **El ajuste del hito 11 ahora identifica también el par de giro de cada par de válvulas.** Las dos válvulas de un par nunca empujan igual. El ensayo sujeta el rumbo con la rueda, así que el par sale del balance de momento angular: τ·dur = I·Δω + ∫ par de la rueda. `aplicar()` reparte el empuje entre las dos válvulas.

| Prueba | Resultado |
|---|---|
| Par de giro identificado frente al verdadero («robots» 7–10, 16 pares) | a ±0,7 mN·m (los verdaderos, hasta 4,1 mN·m) ✓ |
| Espejo sin ROS (`tests/espejo.test.ts`), 30 s con pulsos y deriva, ventanas de 10 s | nominal 1,1 / 2,4 / 1,6 cm; ajustado 0,3 / 1,1 / 0,5 cm ✓ |
| `ejecutar.cmd espejo`: `acoplar.py` lleva al «robot» 8 al objetivo con el gemelo ajustado en vivo | `/gemelo/error` a 30,0 Hz; mediana 0,47 cm, p95 2,6 cm (el máximo, 9,2 cm, en el contacto del acople); un solo publicador de `/clock` y de la pose ✓ |

Antes de la telemetría y del par, el mismo ejemplo daba una mediana de 15,5 cm. La rueda da unos 5 rad/s² al caza: 20 ms de error en el instante de una orden, o un par de válvulas sin modelar, son grados de rumbo en pocos segundos, y en lazo cerrado el controlador lo amplifica.

**Fuera de alcance: el hardware en el lazo con el robot de 04.** Dársena es un simulador: un Gazebo con sus fallos arreglados, que funcione en Windows y sea más útil. No depende de los proyectos de hardware de la estación. La parte de simulador está hecha y probada con un robot sustituto: el espejo en vivo, la telemetría `/caza/actuadores` de `api-rpo.md` y la paridad `entorno:=sim|real` (MoveIt mueve el UR5e en el URSim). Si algún día existe el robot y su firmware cumple `api-rpo.md`, se conecta sin cambios.

Lo aprendido:
- **La penetración de una pinza casi nunca está en las almohadillas**: estaba en el mecanismo de los dedos, que roza la pieza si entra demasiado, y en la palma, que la empuja hacia arriba al levantarla. Hay que ajustar el contacto de todo lo que puede tocar la pieza, no solo de lo que debería tocarla.
- **Un servidor de servicios de rmw_zenoh necesita el hash del tipo antes de que aparezca ningún cliente.** No se puede aprender del grafo, como con los topics: se toma del JSON que instala ROS (`share/std_srvs/srv/*.json`). La respuesta lleva en el adjunto el número de secuencia de la petición.

## Interfaz revisada (tras el hito 17)
Lo que pedía el uso real de la página:
- **Un solo «Abrir»** (Nuevo, Ejemplos, Escenarios): el selector de escena, el de escenarios y el de plantillas parecían lo mismo. Los ejemplos se abren como escenarios editables (`mundo.tipo: predefinido`, ahora con `objetos`).
- **Mover sin retardo**: arrastrar ya no recompila; `src/escenarios/mover.ts` cambia en sitio el qpos (cuerpos libres), `body_pos`/`body_quat` (fijos) o `geom_pos`/`geom_quat` (objetos fijos). Al soltar solo se apunta en el JSON.
- **Articulaciones**: deslizadores por articulación (servos de posición: también su consigna) y `modelos[i].postura`, que se aplica tras el keyframe.
- **Sensores y topics a la vista**: monitor de lo publicado en el runner (frecuencia, tamaño), `entradas()` con lo que escucha la escena y qué mueve, vistas previas (`src/view/previas.ts`: barrido del lidar, nube desde arriba, IMU, valores).
- **Reasignación de topics** (`ros.remap`): en el puente, al publicar y al suscribirse (las suscripciones se declaran con el nombre nuevo y el antiguo deja de contar), también en el Worker de la cámara.
- **Fallos** solo donde aplican (laboratorios RPO), con controles en vez de texto libre.
- **Mundo**: tamaño del suelo y gravedad en las propiedades; rejilla de 1 m; plantilla de 100 × 100 m.
- **Exportar**: JSON del escenario, MJCF con mallas en .zip (`src/view/zip.ts`, sin compresión) y vídeo WebM de la vista; `?grabar=s&nombre=x` lo deja en `videos/`. URDF desde `/robot_description` (`src/tools/robot_description.py` en WSL, mallas `package://` incluidas).

| Prueba | Resultado |
|---|---|
| Mover objeto fijo, libre y el UR5e sin recompilar (test) | poses exactas; el brazo entero se desplaza lo mismo ✓ |
| Articulación a 0,8 rad y 1 s de simulación (test) | se mantiene (servo de posición) ✓ |
| Postura del escenario | aplicada al cargar; se conserva al reiniciar en la página ✓ |
| `/joint_commands` → `/ur/joint_commands` con ROS real | `ros2 topic pub` al nombre nuevo mueve el brazo; el antiguo se ignora ✓ |

## Demos: ajedrez con el UR5e y dos drones en cola
Tareas de demostración que corren dentro de la simulación, en la página y sin interfaz (`tarea` en el escenario, `src/core/tareas.ts`):
- **`escenarios/ur5e-ajedrez.json`**: el UR5e con la Robotiq 2F-85 juega la apertura italiana (1. e4 e5 2. Cf3 Cc6 3. Ac4 Ac5) en un tablero de 36 cm con las 32 piezas. La cinemática inversa (mínimos cuadrados amortiguados con `mj_jacSite` del punto de agarre, pinza vertical) se resuelve al empezar; luego se interpola en articulaciones con perfil coseno. La pinza se abre solo lo justo (mando 150 de 255): abierta del todo tocaría las piezas vecinas.
- **`escenarios/crazyflie-cola.json`**: dos Crazyflie recorren la misma curva cerrada (Catmull-Rom por 8 puntos, con dos puertas) a 0,6 m/s, separados 2 s, tres vueltas, y aterrizan. Varios drones con prefijo: un autopiloto y un estimador por dron, y sus topics en `/<prefijo>/crazyflie/…`. El autopiloto acepta velocidad y aceleración de referencia (como el seguidor de trayectorias del firmware): sin ellas iba 30 cm por detrás del punto móvil.
- **Vídeos**: `?escena=escenario:<x>&limpio=1&lienzo=1280x720&grabar=<s>&nombre=<x>&orbitar=<°/s>` graba la vista a 30 fps y la deja en `videos/` (no va al repo). En una ventana tapada el navegador deja de pintar: se graba en una ventana de Edge aparte con `--disable-backgrounding-occluded-windows`.

| Prueba (`tests/demos.test.ts`) | Resultado |
|---|---|
| Ajedrez: 6 jugadas | cada pieza a 0,8–2,9 mm de su casilla, de pie (< 0,1°), ninguna otra movida; error de la IK < 1 mm; 27 s |
| Cola: seguimiento de la ruta | error medio 0,5 cm, máximo 2,3 cm; separación mínima 1,12 m; los dos aterrizan |

Arreglado de paso:
- **Fuga de memoria en `Sim.contactos()`**: `data.contact` crea una copia de la lista en cada acceso y no se libera. Con 32 piezas apoyadas, el vigilante (10 Hz) agotaba los 2 GB de WASM en medio minuto, también en la página.
- **El keyframe de un modelo pisaba la x, y de su colocación** (con dos drones, el primero aparecía en el origen).

## Orden
12 → 15 → 14 → 13 → 16 → 17: primero la biblioteca y los sensores (los ejemplos se construyen con ellos), luego el gestor y los ejemplos, y al final la paridad y los arreglos.
