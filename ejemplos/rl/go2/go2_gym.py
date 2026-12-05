"""Entorno de entrenamiento del Go2 de Dársena (hito 17): la política residual sobre la marcha en lazo cerrado.

Cada entorno es un proceso de Node (bench/.gym-go2.mjs, `npm run build:gym-go2`); la observación y la recompensa las
calcula Dársena (src/gym/go2.ts), con el mismo código que usa la política al ejecutarse. Acción: Box(12) en −1…1
(×0,2 rad sobre las consignas de cadera, muslo y pantorrilla de cada pata), a 50 Hz.

    from go2_gym import VecGo2
    venv = VecGo2(8, semilla=1)   # VecEnv de Stable-Baselines3: 8 procesos en paralelo
"""
import json
import os
import subprocess

import numpy as np
from gymnasium import spaces
from stable_baselines3.common.vec_env import VecEnv

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
SERVIDOR = os.path.join(RAIZ, 'bench', '.gym-go2.mjs')
OBS = spaces.Box(-np.inf, np.inf, shape=(50,), dtype=np.float32)
ACC = spaces.Box(-1.0, 1.0, shape=(12,), dtype=np.float32)


class Proceso:
    def __init__(self):
        if not os.path.exists(SERVIDOR):
            raise FileNotFoundError(f'falta {SERVIDOR}: ejecuta «npm run build:gym-go2» en {RAIZ}')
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
            self.p.wait(timeout=5)
        except Exception:
            self.p.kill()


class VecGo2(VecEnv):
    """N entornos en N procesos de Node que avanzan a la vez: se manda a todos y luego se lee de todos."""

    def __init__(self, n, semilla=1):
        self.procs = [Proceso() for _ in range(n)]
        self.semillas = [semilla + i for i in range(n)]
        self.acciones = None
        self.devueltas = [0.0] * n
        self.largos = [0] * n
        super().__init__(n, OBS, ACC)

    def _reset_uno(self, i):
        self.procs[i].enviar({'op': 'reset', 'semilla': self.semillas[i]})
        self.semillas[i] += self.num_envs
        self.devueltas[i] = 0.0
        self.largos[i] = 0

    def reset(self):
        for i in range(self.num_envs):
            self._reset_uno(i)
        return np.stack([np.array(p.recibir()['obs'], dtype=np.float32) for p in self.procs])

    def step_async(self, acciones):
        for p, a in zip(self.procs, acciones):
            p.enviar({'op': 'step', 'accion': [float(x) for x in a]})

    def step_wait(self):
        obs, rew, done, infos = [], [], [], []
        for i, p in enumerate(self.procs):
            r = p.recibir()
            o = np.array(r['obs'], dtype=np.float32)
            info = dict(r['info'])
            self.devueltas[i] += r['recompensa']
            self.largos[i] += 1
            fin = r['fin'] or r['truncado']
            if fin:
                info['terminal_observation'] = o
                info['TimeLimit.truncated'] = r['truncado'] and not r['fin']
                info['episode'] = {'r': self.devueltas[i], 'l': self.largos[i]}
                self._reset_uno(i)
                o = np.array(p.recibir()['obs'], dtype=np.float32)
            obs.append(o)
            rew.append(r['recompensa'])
            done.append(fin)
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
