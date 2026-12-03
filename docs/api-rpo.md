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
| `/clock` | `rosgraph_msgs/Clock` | 50 Hz | Tiempo de simulación (los nodos usan `use_sim_time`) |

## Modo orbital
- Marco de Hill del objetivo, que es el origen: x radial (hacia fuera), y a lo largo de la órbita, z normal.
- Órbita circular de 400 km (n = 1,13·10⁻³ rad/s), sin gravedad y con la aceleración de Clohessy-Wiltshire aplicada en cada paso.
- El caza empieza 3 m por detrás en V-bar, mirando al objetivo, y tiene 6 GDL.

## Ejemplo
`ejemplos/rpo/acoplar.py`: guiado en dos fases (punto de espera a 12 cm y aproximación final a 2 cm/s) con válvulas todo/nada y la rueda para el rumbo. Acopla en la mesa en 14,5 s y en órbita, sin cambiar nada, en 85 s.
