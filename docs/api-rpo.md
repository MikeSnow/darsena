# API del laboratorio RPO

Es la misma en Dársena (escenas `mesa_rpo` y `orbita_rpo`) y en el robot real del subproyecto **04-robot-rpo**, cuyo firmware del ESP32 y cuyo tracking ArUco deberán publicar y escuchar exactamente esto. Así, un controlador probado en simulación se prueba en la mesa sin cambiar ni una línea.

## Órdenes (hacia el caza)
| Topic | Tipo | Significado |
|---|---|---|
| `/caza/valvulas` | `std_msgs/UInt16` | Una válvula por bit (1 = abierta, 0,2 N cada una). Bits 0–7: mesa; 8–11: ±z, solo en órbita. Si no llegan órdenes en 0,5 s se cierran todas (watchdog) |
| `/caza/rueda` | `std_msgs/Float32` | Par de la rueda de reacción [N·m], saturado a ±0,02. El cuerpo gira al revés |

Reparto de las válvulas (marco del caza: x hacia la sonda, y a la izquierda, centro en el eje de la rueda):

| Bit | Posición [m] | Fuerza sobre el caza | Par en z |
|---|---|---|---|
| 0 | (+0,07, +0,07) | −x | + |
| 1 | (+0,07, −0,07) | −x | − |
| 2 | (−0,07, +0,07) | +x | − |
| 3 | (−0,07, −0,07) | +x | + |
| 4 | (+0,07, +0,07) | −y | − |
| 5 | (−0,07, +0,07) | −y | + |
| 6 | (+0,07, −0,07) | +y | + |
| 7 | (−0,07, −0,07) | +y | − |
| 8, 9 | (±0,07, 0) | +z | (cabeceo) |
| 10, 11 | (±0,07, 0) | −z | (cabeceo) |

Recetas:
- Fuerza +x: bits 2 y 3. Fuerza −x: bits 0 y 1. Igual en y con 6–7 y 4–5.
- Par puro +z: bits 0 y 3. Par puro −z: bits 1 y 2.

## Medidas (desde el caza y la mesa)
| Topic | Tipo | Frecuencia | Modelo de error |
|---|---|---|---|
| `/caza/pose_cenital`, `/objetivo/pose_cenital` | `geometry_msgs/PoseStamped` (marco `mesa` o `lvlh`) | 30 Hz | Webcam cenital con ArUco: σ 2 mm en posición, 0,3° en rumbo; 50 ms de retardo (el sello es el instante de la captura) |
| `/caza/imu` | `sensor_msgs/Imu` | 200 Hz | IMU MEMS: ruido blanco, sesgo inicial y paseo del sesgo |
| `/caza/tof` | `sensor_msgs/Range` | 50 Hz | ToF en el morro (alcance 1,2 m), σ 3 mm; `inf` si no ve nada |
| `/acople` | `std_msgs/Bool` | al cambiar | `true` cuando la sonda entra en el puerto (< 1,2 cm) con menos de 5 cm/s de velocidad relativa |
| `/caza/actuadores` | `geometry_msgs/Vector3Stamped` (marco `caza`) | al cambiar y cada 0,1 s | Telemetría de lo **aplicado**: x = máscara efectiva de las válvulas (con fallos), y = par de la rueda [N·m] (con saturación); el sello es el instante en que se aplica. La usa el modo espejo (hito 17): el firmware debe publicarla igual |
| `/clock` | `rosgraph_msgs/Clock` | 50 Hz | Tiempo de simulación (los nodos usan `use_sim_time`). En órbita salía a 5 Hz hasta el hito 7 |

## Modo orbital
- Marco de Hill del objetivo, que es el origen: x radial (hacia fuera), y a lo largo de la órbita, z normal.
- Órbita circular de 400 km (n = 1,13·10⁻³ rad/s), sin gravedad y con la aceleración de Clohessy-Wiltshire aplicada en cada paso.
- El caza empieza 3 m por detrás en V-bar, mirando al objetivo, y tiene 6 GDL.

## Órbita «de verdad» (escena `orbita_real`, hito 7)
La misma API, y además:
- El objetivo sigue una órbita propagada (la de la Estación Espacial: 400 km, 51,6°) con J2, arrastre, presión de radiación solar y sombra cónica de la Tierra. El caza se mueve con la aceleración relativa exacta (sin linealizar), con su propio arrastre y su propia radiación.
- **Propelente**: 0,2 kg de CO₂ (Isp 45 s): cada válvula abierta gasta 0,45 g/s. La masa y la inercia del caza bajan, y sin propelente las válvulas no empujan.
- **Rueda**: se satura a 600 rad/s (en ese sentido ya no da par).
- **Giróscopo**: mide el giro inercial (el del caza en LVLH más el del propio LVLH, n = 1,13·10⁻³ rad/s).
- **Cámara de navegación** en el morro (`/camera/image_raw`), con la luz del Sol y la sombra de la Tierra.

| Topic | Tipo | Frecuencia | Modelo de error |
|---|---|---|---|
| `/caza/star_tracker` | `geometry_msgs/QuaternionStamped` (marco `eci`: cuerpo → inercial) | 5 Hz | 5″ en los ejes cruzados y 40″ en el de visión (+z del caza); nada si el Sol está a menos de 30° del eje |
| `/caza/sol` | `geometry_msgs/Vector3Stamped` (marco `caza`, unitario) | 10 Hz | 0,5° por eje; campo de ±60° alrededor de +z; nada en sombra |
| `/caza/magnetometro` | `sensor_msgs/MagneticField` [T] (marco `caza`) | 10 Hz | Dipolo inclinado de IGRF; 100 nT de ruido y 300 nT de sesgo por eje |
| `/caza/gnss` | `nav_msgs/Odometry` (marco `eci`: posición y velocidad) | 1 Hz | 5 m y 5 cm/s por eje; 0,2 s de latencia (sello = instante de la medida) |
| `/caza/propelente` | `std_msgs/Float32` [kg] | 1 Hz | — |

| Orden | Tipo | Significado |
|---|---|---|
| `/caza/magnetopar` | `geometry_msgs/Vector3` | Dipolo de los magnetopares en el cuerpo [A·m²], saturado a ±0,2. Par = m × B (unos 6 µN·m como mucho: para desaturar la rueda poco a poco) |
| `/darsena/fallo` | `std_msgs/String` | Fallo programado en tiempo simulado (en cualquier escena): `en 30 valvula 2 abierta`, `valvula 2 cerrada`, `rueda parada`, `imu sesgo z 0.01`, `sensor gnss perdido` (`imu`, `star_tracker`, `sol`, `magnetometro`, `gnss`, `camara`, `tof`), `limpiar` |

## Ensayos para el gemelo
Para ajustar la simulación al robot real (`npm run gemelo -- identificacion.json validacion.json`, ver `src/gemelo/`), la mesa graba dos ensayos en JSON:

```json
{ "fuente": "robot",
  "ordenes": [{ "t": 1.0, "mascara": 12, "rueda": 0.001 }],
  "poses":   [{ "t": 1.033, "x": -0.012, "y": 0.004, "th": 0.02 }] }
```
`ordenes` son las que se mandaron (`/caza/valvulas` y `/caza/rueda`, con su instante) y `poses`, las de `/caza/pose_cenital` (instante de captura, x, y y rumbo). Basta un `ros2 bag record` de esos topics durante el ensayo.
- **Identificación**: 1 s quieto; luego, tres veces, pulsos de 0,3 s de cada par (+x: válvulas 2 y 3; −x: 0 y 1; +y: 6 y 7; −y: 4 y 5), cada uno seguido de 1,5 s de deriva libre, con la rueda sujetando el rumbo.
- **Validación**: desde una esquina (lejos del objetivo), un pulso de 0,1 s de +x y 10 s de deriva libre con la rueda parada.

## Ejemplos
- `ejemplos/rpo/acoplar.py`: guiado en dos fases (punto de espera a 12 cm y aproximación final a 2 cm/s) con válvulas todo/nada y la rueda para el rumbo. Funciona sin cambios en la mesa, en la órbita de Hill y en `orbita_real`.
- `ejemplos/rpo/acoplar_fdir.py` (`ejecutar.cmd acople-fallo`): el mismo guiado con una válvula que se queda abierta. Detecta el fallo con el acelerómetro, aísla la válvula con el giróscopo, deja abierta la válvula pareja que anula su fuerza y su par, y sigue con un reparto de válvulas sin par. Si el propelente baja de la reserva, aborta.

Parejas que se anulan (misma línea de acción, sentidos opuestos): 0↔2, 1↔3, 4↔6, 5↔7.
