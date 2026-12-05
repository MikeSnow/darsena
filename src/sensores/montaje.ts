// Sensores del catálogo montados en un modelo (hito 15). La ficha del modelo dice qué sensor va en qué site
// («sensores»: [{ "tipo": "os1_64", "site": "lidar" }]); aquí se añaden los sensores de MuJoCo que hacen falta
// (giróscopo, acelerómetro, posición, fuerza) y, en cada paso, se miden con el modelo de error de su hoja de datos y
// se publican en los topics, tipos y marcos de su driver real. Las cámaras se renderizan en el navegador
// (src/camara.worker.ts), no aquí.
import { Barometro, MagnetometroTerrestre, Termometro } from '../core/ambientales';
import { ForceTorque, Gps, Imu, Lidar, Lidar3D } from '../core/sensors';
import type { Sim } from '../core/sim';
import type { Rng } from '../core/rng';
import { encodeFluidPressure, encodeMagneticField, encodeTemperature, encodeImu, encodeLaserScan, encodeNavSatFix, encodePointCloud2, encodeWrenchStamped, toTime } from '../ros/msgs';
import { registrarQos } from '../ros/rmwZenoh';
import { fuerzaDesdeParametros, gnssDesdeParametros, imuDesdeParametros, lidar2dDesdeParametros, lidar3dDesdeParametros, tipoDds, topicDe, type FichaSensor, type TopicRos } from './catalogo';

export interface Montaje {
  ficha: FichaSensor;
  /** Site de montaje (con el prefijo del ejemplar). */
  site: string;
  /** Espacio de nombres de sus topics ('' o «/robot2»). */
  ns: string;
  /** Nombre único (para los sensores de MuJoCo). */
  nombre: string;
}

/** Origen geográfico de las escenas terrestres (ENU local → latitud/longitud). */
export const ORIGEN_GEO = { lat: 45.0, lon: 0.0, alt: 100.0 };

// IMU propia, o la interna de un lidar 3D (OS1) o de una cámara (ZED 2)
const necesitaImu = (f: FichaSensor) => f.tipo === 'imu' || ((f.tipo === 'lidar3d' || f.tipo === 'rgbd') && !!f.parametros.imu);

/** Sensores de MuJoCo que necesitan los montajes (dentro de <sensor>). */
export function sensoresMjcf(montajes: Montaje[]): string {
  const out: string[] = [];
  for (const m of montajes) {
    if (necesitaImu(m.ficha)) out.push(`<gyro name="${m.nombre}_giro" site="${m.site}"/><accelerometer name="${m.nombre}_acel" site="${m.site}"/>`);
    if (m.ficha.tipo === 'gnss') out.push(`<framepos name="${m.nombre}_pos" objtype="site" objname="${m.site}"/>`);
    if (m.ficha.tipo === 'fuerza') out.push(`<force name="${m.nombre}_f" site="${m.site}"/><torque name="${m.nombre}_t" site="${m.site}"/>`);
  }
  return out.join('\n    ');
}

/** Nombre del cuerpo al que va pegado un site (para que el lidar no se vea a sí mismo). */
function cuerpoDeSite(sim: Sim, site: string): string {
  const m = sim.model as unknown as { site_bodyid: Int32Array };
  const id = m.site_bodyid[sim.sites.get(site)!];
  for (const [n, i] of sim.bodies) if (i === id) return n;
  return '';
}

type Publicar = (topic: string, dds: string, payload: Uint8Array, t: number) => void;
interface Activo {
  m: Montaje;
  poll: (sim: Sim, publicar: Publicar) => void;
}

export class SensoresMontados {
  private readonly activos: Activo[] = [];
  /** Última medida de cada topic (para usarla sin ROS: tests, RL). */
  readonly ultimas = new Map<string, { stamp: number; valor: unknown }>();
  /** Topics que publican, tal como los da su ficha (con el espacio de nombres): la autodescripción ROS. */
  readonly publicados: TopicRos[] = [];

  constructor(sim: Sim, montajes: Montaje[], rng: Rng) {
    for (const m of montajes) {
      const r = rng.fork(m.nombre);
      const p = m.ficha.parametros;
      const t = (rol: string): TopicRos => {
        const x = topicDe(m.ficha, rol);
        if (!x) throw new Error(`${m.ficha.id}: su ficha no tiene topic con rol «${rol}»`);
        if (x.qos) registrarQos(m.ns + x.nombre, x.qos);
        const tn = { ...x, nombre: m.ns + x.nombre };
        if (!this.publicados.some((p) => p.nombre === tn.nombre)) this.publicados.push(tn);
        return tn;
      };
      const imu = (spec: ReturnType<typeof imuDesdeParametros>, topic: TopicRos) => {
        const s = new Imu({ gyro: `${m.nombre}_giro`, accel: `${m.nombre}_acel`, ...spec }, r.fork('imu'));
        return (sim: Sim, pub: Publicar) => {
          const x = s.poll(sim);
          if (!x) return;
          this.ultimas.set(topic.nombre, { stamp: x.stamp, valor: x.value });
          // covarianzas de la hoja de datos: densidad² × ancho de banda (≈ tasa/2)
          const bw = spec.rate / 2;
          pub(topic.nombre, tipoDds(topic.tipo), encodeImu({ stamp: toTime(x.stamp), frame: topic.frame_id ?? '', gyro: x.value.gyro, accel: x.value.accel, gyroCov: spec.gyroNoise.white ** 2 * bw, accelCov: spec.accelNoise.white ** 2 * bw }), x.stamp);
        };
      };
      const polls: Activo['poll'][] = [];
      switch (m.ficha.tipo) {
        case 'imu':
          polls.push(imu(imuDesdeParametros(p), t('imu')));
          break;
        case 'lidar3d': {
          const s = new Lidar3D({ site: m.site, body: cuerpoDeSite(sim, m.site), ...lidar3dDesdeParametros(p) }, r.fork('lidar'));
          const tn = t('nube');
          polls.push((sim, pub) => {
            const x = s.poll(sim);
            if (!x) return;
            this.ultimas.set(tn.nombre, { stamp: x.stamp, valor: x.value });
            pub(tn.nombre, tipoDds(tn.tipo), encodePointCloud2({ stamp: toTime(x.stamp), frame: tn.frame_id ?? '', xyz: x.value.xyz, canal: x.value.canal, intensidad: x.value.intensidad, reflectividad: x.value.reflectividad, ambiente: x.value.ambiente }), x.stamp);
          });
          if (p.imu) polls.push(imu(imuDesdeParametros(p.imu as Record<string, unknown>), t('imu')));
          break;
        }
        case 'lidar2d': {
          const spec = lidar2dDesdeParametros(p);
          const s = new Lidar({ site: m.site, body: cuerpoDeSite(sim, m.site), ...spec }, r.fork('lidar'));
          const ts = t('scan');
          polls.push((sim, pub) => {
            const x = s.poll(sim);
            if (!x) return;
            this.ultimas.set(ts.nombre, { stamp: x.stamp, valor: x.value });
            pub(ts.nombre, tipoDds(ts.tipo), encodeLaserScan({ stamp: toTime(x.stamp), frame: ts.frame_id ?? '', angleMin: x.value.angleMin, angleInc: x.value.angleInc, ranges: x.value.ranges, rangeMin: spec.rangeMin, rangeMax: spec.rangeMax, scanTime: 1 / spec.rate, intensidades: x.value.intensidades }), x.stamp);
          });
          break;
        }
        case 'gnss': {
          const spec = gnssDesdeParametros(p);
          const s = new Gps({ pos: `${m.nombre}_pos`, ...spec }, r.fork('gnss'));
          const tf = t('fix');
          polls.push((sim, pub) => {
            const x = s.poll(sim);
            if (!x) return;
            this.ultimas.set(tf.nombre, { stamp: x.stamp, valor: x.value });
            const R = 6378137;
            const lat = ORIGEN_GEO.lat + (x.value[1] / R) * (180 / Math.PI);
            const lon = ORIGEN_GEO.lon + (x.value[0] / (R * Math.cos((ORIGEN_GEO.lat * Math.PI) / 180))) * (180 / Math.PI);
            const varH = spec.sigmaH ** 2 + spec.sigmaBias ** 2;
            const varV = spec.sigmaV ** 2 + spec.sigmaBias ** 2;
            pub(tf.nombre, tipoDds(tf.tipo), encodeNavSatFix({ stamp: toTime(x.stamp), frame: tf.frame_id ?? '', lat, lon, alt: ORIGEN_GEO.alt + x.value[2], varH, varV }), x.stamp);
          });
          break;
        }
        case 'fuerza': {
          const s = new ForceTorque({ force: `${m.nombre}_f`, torque: `${m.nombre}_t`, ...fuerzaDesdeParametros(p) }, r.fork('ft'));
          const tw = t('wrench');
          polls.push((sim, pub) => {
            const x = s.poll(sim);
            if (!x) return;
            this.ultimas.set(tw.nombre, { stamp: x.stamp, valor: x.value });
            pub(tw.nombre, tipoDds(tw.tipo), encodeWrenchStamped({ stamp: toTime(x.stamp), frame: tw.frame_id ?? '', force: x.value.force, torque: x.value.torque }), x.stamp);
          });
          break;
        }
        case 'rgbd': {
          // la imagen la renderiza el navegador; aquí, sus sensores internos (ZED 2): la IMU y, si la ficha dice que
          // se publican (el driver no lo hace por defecto), el barómetro y el magnetómetro
          if (p.imu) polls.push(imu(imuDesdeParametros(p.imu as Record<string, unknown>), t('imu')));
          const baro = p.barometro as Record<string, number | boolean> | undefined;
          if (baro?.publicar) {
            const s = new Barometro({ site: m.site, hz: Number(baro.hz), sigma: Number(baro.sigma_pa), deriva: Number(baro.deriva_pa_rts ?? 0), altitudOrigen: ORIGEN_GEO.alt }, r.fork('baro'));
            const tb = t('baro');
            polls.push((sim, pub) => {
              const x = s.poll(sim);
              if (!x) return;
              this.ultimas.set(tb.nombre, { stamp: x.stamp, valor: x.presion });
              pub(tb.nombre, tipoDds(tb.tipo), encodeFluidPressure({ stamp: toTime(x.stamp), frame: tb.frame_id ?? '', presion: x.presion, varianza: Number(baro.sigma_pa) ** 2 }), x.stamp);
            });
          }
          // temperaturas de la IMU y de las dos cámaras (calentamiento hasta su régimen)
          const tem = p.temperatura as Record<string, unknown> | undefined;
          if (tem?.publicar)
            for (const [rol, subida] of Object.entries(tem.subida_grados as Record<string, number>)) {
              const s = new Termometro({ hz: Number(tem.hz), ambiente: Number(tem.ambiente_grados ?? 25), subida, tau: Number(tem.tau_s ?? 300), sigma: Number(tem.sigma_grados ?? 0.05) }, r.fork(rol));
              const tt = t(rol);
              polls.push((sim, pub) => {
                const x = s.poll(sim);
                if (!x) return;
                this.ultimas.set(tt.nombre, { stamp: x.stamp, valor: x.temperatura });
                pub(tt.nombre, tipoDds(tt.tipo), encodeTemperature({ stamp: toTime(x.stamp), frame: tt.frame_id ?? '', temperatura: x.temperatura, varianza: Number(tem.sigma_grados ?? 0.05) ** 2 }), x.stamp);
              });
            }
          const mag = p.magnetometro as Record<string, number | boolean> | undefined;
          if (mag?.publicar) {
            const s = new MagnetometroTerrestre(
              {
                site: m.site,
                hz: Number(mag.hz),
                intensidad: Number(mag.campo_ut ?? 47) * 1e-6,
                inclinacion: (Number(mag.inclinacion_grados ?? 61) * Math.PI) / 180,
                declinacion: (Number(mag.declinacion_grados ?? 1) * Math.PI) / 180,
                sigma: Number(mag.sigma_ut) * 1e-6,
                hierroDuro: Number(mag.hierro_duro_ut ?? 0) * 1e-6,
              },
              r.fork('mag'),
            );
            const tm = t('mag');
            polls.push((sim, pub) => {
              const x = s.poll(sim);
              if (!x) return;
              this.ultimas.set(tm.nombre, { stamp: x.stamp, valor: x.campo });
              pub(tm.nombre, tipoDds(tm.tipo), encodeMagneticField({ stamp: toTime(x.stamp), frame: tm.frame_id ?? '', b: x.campo, varianza: (Number(mag.sigma_ut) * 1e-6) ** 2 }), x.stamp);
            });
          }
          break;
        }
        default:
          // espacio y codificadores: los usa el laboratorio / ros2_control
          break;
      }
      for (const poll of polls) this.activos.push({ m, poll });
    }
  }

  get cuantos() {
    return this.activos.length;
  }

  /** Llamar tras cada paso de física. */
  poll(sim: Sim, publicar: Publicar) {
    for (const a of this.activos) a.poll(sim, publicar);
  }
}
