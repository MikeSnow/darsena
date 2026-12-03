"""Entorno Gymnasium de acople en la mesa de aire de Dársena (hito 8).

Cada entorno es un proceso de Node (bench/.gym.mjs, `npm run build:gym`) que simula la escena y habla JSON por
stdin/stdout. Se avanza en lockstep: la simulación solo se mueve cuando llega la acción.

Observación (solo lo que tendrá el robot real: cámara cenital con ruido y retardo, y giróscopo), en el marco del
caza: error de posición al punto de acople, velocidad estimada, error de rumbo (seno y coseno), giro y la última
acción. Acción: Discrete(27) = fuerza en x, fuerza en y y par de la rueda, cada uno en {−1, 0, +1}; las válvulas
se reparten por signos como en acoplar.py. Recompensa (con la verdad: es simulación): acercar la sonda al puerto,
gastar poco y acoplar (+10); chocar contra el objetivo termina el episodio (−2).

    from darsena_gym import DarsenaAcople, VecDarsena
    env = DarsenaAcople(semilla=1)           # gymnasium.Env
    venv = VecDarsena(8, semilla=1)          # VecEnv de Stable-Baselines3: 8 procesos en paralelo
"""
import json
import math
import os
import subprocess

import gymnasium as gym
import numpy as np
from gymnasium import spaces

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SERVIDOR = os.path.join(RAIZ, 'bench', '.gym.mjs')
SONDA, PUERTO = 0.116, 0.095
PERIODO = 0.1  # s simulados por paso de control (10 Hz)
PASOS_MAX = 300  # 30 s
RUEDA = 0.01  # N·m por unidad de acción


def mascara(fx, fy):
    """Válvulas por signos (el mismo reparto que valvulasPara de Dársena)."""
    m = 0
    if fx > 0:
        m |= (1 << 2) | (1 << 3)
    elif fx < 0:
        m |= (1 << 0) | (1 << 1)
    if fy > 0:
        m |= (1 << 6) | (1 << 7)
    elif fy < 0:
        m |= (1 << 4) | (1 << 5)
    return m


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


class Proceso:
    """Una simulación de Dársena en un proceso de Node."""

    def __init__(self):
        if not os.path.exists(SERVIDOR):
            raise FileNotFoundError(f'falta {SERVIDOR}: ejecuta «npm run build:gym» en {RAIZ}')
        self.p = subprocess.Popen(['node', SERVIDOR], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                  text=True, bufsize=1, cwd=RAIZ)

    def enviar(self, orden):
        self.p.stdin.write(json.dumps(orden) + '\n')
        self.p.stdin.flush()

    def recibir(self):
        r = json.loads(self.p.stdout.readline())
        if 'error' in r:
            raise RuntimeError(r['error'])
        return r

    def cerrar(self):
        try:
            self.enviar({'op': 'cerrar'})
        except OSError:
            pass
        self.p.wait(timeout=5)


class Tarea:
    """Observación y recompensa a partir del estado que devuelve Dársena (comparten entorno simple y vectorizado)."""

    def __init__(self):
        self.prev = None
        self.d_prev = None
        self.accion = (0, 0, 0)
        self.vel = np.zeros(2)
        self.pasos = 0

    def reiniciar(self, e):
        self.prev = e['medidas']['caza']
        self.d_prev = math.hypot(*e['verdad']['sondaPuerto'])
        self.accion = (0, 0, 0)
        self.vel = np.zeros(2)
        self.pasos = 0
        return self.observacion(e)

    def observacion(self, e):
        c, o = e['medidas']['caza'], e['medidas']['objetivo']
        cx, cy, cpsi, ct = c
        ox, oy, opsi = o[0], o[1], o[2]
        # velocidad por diferencias de la cámara (filtrada)
        if self.prev is not None and ct > self.prev[3]:
            v = np.array([(cx - self.prev[0]) / (ct - self.prev[3]), (cy - self.prev[1]) / (ct - self.prev[3])])
            self.vel = 0.5 * self.vel + 0.5 * v
        self.prev = c
        ax, ay = math.cos(opsi), math.sin(opsi)
        # dónde debe estar el centro del caza con la sonda en la boca del puerto
        objx, objy = ox + (PUERTO + SONDA) * ax, oy + (PUERTO + SONDA) * ay
        cs, sn = math.cos(cpsi), math.sin(cpsi)
        ex, ey = objx - cx, objy - cy
        e_b = (cs * ex + sn * ey, -sn * ex + cs * ey)
        v_b = (cs * self.vel[0] + sn * self.vel[1], -sn * self.vel[0] + cs * self.vel[1])
        er = angulo(cpsi - (opsi + math.pi))
        return np.array([e_b[0] / 0.3, e_b[1] / 0.3, v_b[0] / 0.1, v_b[1] / 0.1, math.sin(er), math.cos(er), e['medidas']['giro'],
                         self.accion[0], self.accion[1], self.accion[2]], dtype=np.float32)

    def orden(self, a):
        fx, fy, wz = a % 3 - 1, (a // 3) % 3 - 1, a // 9 - 1
        self.accion = (fx, fy, wz)
        return {'op': 'step', 'mascara': mascara(fx, fy), 'rueda': -RUEDA * wz, 'periodo': PERIODO}

    def paso(self, e):
        """(obs, recompensa, terminado, truncado, info) tras un paso."""
        self.pasos += 1
        obs = self.observacion(e)
        d = math.hypot(*e['verdad']['sondaPuerto'])
        r = 10.0 * (self.d_prev - d) - 0.002 * (abs(self.accion[0]) + abs(self.accion[1]))
        self.d_prev = d
        terminado = False
        info = {'acoplado': e['acoplado'], 'dv': e['dv']}
        if e['acoplado']:
            r += 10.0
            terminado = True
        elif d < 0.02 and e['verdad']['vRel'] > 0.08:
            r -= 2.0
            terminado = True
            info['choque'] = True
        truncado = not terminado and self.pasos >= PASOS_MAX
        return obs, float(r), terminado, truncado, info


OBS = spaces.Box(-np.inf, np.inf, shape=(10,), dtype=np.float32)
ACC = spaces.Discrete(27)


class DarsenaAcople(gym.Env):
    """Un entorno (un proceso de Node)."""

    observation_space = OBS
    action_space = ACC

    def __init__(self, semilla=1, aleatorizar=True):
        self.proc = Proceso()
        self.tarea = Tarea()
        self.semilla = semilla
        self.aleatorizar = aleatorizar

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.semilla = seed
        self.proc.enviar({'op': 'reset', 'semilla': int(self.semilla), 'aleatorizar': self.aleatorizar})
        self.semilla += 1  # el siguiente episodio, otro mundo
        e = self.proc.recibir()
        return self.tarea.reiniciar(e), {'mundo': e['mundo']}

    def step(self, accion):
        self.proc.enviar(self.tarea.orden(int(accion)))
        return self.tarea.paso(self.proc.recibir())

    def close(self):
        self.proc.cerrar()


try:
    from stable_baselines3.common.vec_env import VecEnv

    class VecDarsena(VecEnv):
        """N entornos en N procesos de Node que avanzan a la vez: se manda a todos y luego se lee de todos."""

        def __init__(self, n, semilla=1, aleatorizar=True):
            self.procs = [Proceso() for _ in range(n)]
            self.tareas = [Tarea() for _ in range(n)]
            # semillas separadas por entorno: el entorno i usa semilla + i, + i + n, + i + 2n…
            self.semillas = [semilla + i for i in range(n)]
            self.aleatorizar = aleatorizar
            self.acciones = None
            super().__init__(n, OBS, ACC)

        def _reset_uno(self, i):
            self.procs[i].enviar({'op': 'reset', 'semilla': self.semillas[i], 'aleatorizar': self.aleatorizar})
            self.semillas[i] += self.num_envs

        def reset(self):
            for i in range(self.num_envs):
                self._reset_uno(i)
            return np.stack([t.reiniciar(p.recibir()) for p, t in zip(self.procs, self.tareas)])

        def step_async(self, acciones):
            for p, t, a in zip(self.procs, self.tareas, acciones):
                p.enviar(t.orden(int(a)))

        def step_wait(self):
            obs, rew, done, infos = [], [], [], []
            for i, (p, t) in enumerate(zip(self.procs, self.tareas)):
                o, r, term, trunc, info = t.paso(p.recibir())
                if term or trunc:
                    info['terminal_observation'] = o
                    info['TimeLimit.truncated'] = trunc and not term
                    self._reset_uno(i)
                    o = t.reiniciar(p.recibir())
                obs.append(o)
                rew.append(r)
                done.append(term or trunc)
                infos.append(info)
            return np.stack(obs), np.array(rew, dtype=np.float32), np.array(done), infos

        def close(self):
            for p in self.procs:
                p.cerrar()

        def get_attr(self, nombre, indices=None):
            return [getattr(self, nombre, None) for _ in self._get_indices(indices)]

        def set_attr(self, nombre, valor, indices=None):
            pass

        def env_method(self, metodo, *args, indices=None, **kwargs):
            return [None for _ in self._get_indices(indices)]

        def env_is_wrapped(self, clase, indices=None):
            return [False for _ in self._get_indices(indices)]

        def seed(self, seed=None):
            return [None] * self.num_envs
except ImportError:  # sin Stable-Baselines3: solo el entorno simple
    pass
