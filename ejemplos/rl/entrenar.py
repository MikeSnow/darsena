"""Hito 8: PPO (Stable-Baselines3) que aprende a acoplar en la mesa de aire con el mundo aleatorizado.

  .venv/Scripts/python ejemplos/rl/entrenar.py [pasos=1500000] [entornos=8] [--continuar]
Guarda la política en ejemplos/rl/modelos/ppo_acople.zip y, cada 100 000 pasos, la tasa de acople de los
últimos episodios. Luego: ejemplos/rl/evaluar.py.
"""
import os
import sys
import time

import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import VecMonitor

from darsena_gym import VecDarsena

AQUI = os.path.dirname(os.path.abspath(__file__))


class Progreso(BaseCallback):
    """Cada cierto número de pasos, la tasa de acople y la recompensa de los últimos episodios."""

    def __init__(self, cada=100_000):
        super().__init__()
        self.cada = cada
        self.siguiente = cada
        self.fin = []  # 1 si acopló
        self.t0 = time.time()

    def _on_training_start(self):
        self.siguiente = self.num_timesteps + self.cada  # al continuar, num_timesteps no empieza en 0

    def _on_step(self):
        for info, hecho in zip(self.locals['infos'], self.locals['dones']):
            if hecho:
                self.fin.append(1 if info.get('acoplado') else 0)
        if self.num_timesteps >= self.siguiente:
            ult = self.fin[-200:]
            tasa = 100 * sum(ult) / max(1, len(ult))
            print(f'{self.num_timesteps:>9} pasos · {time.time() - self.t0:6.0f} s · acoplan {tasa:5.1f} % de los últimos {len(ult)} episodios', flush=True)
            self.siguiente += self.cada
        return True


def main():
    # una red de 128×128 no gana nada con muchos hilos, y compite con los procesos de la simulación
    torch.set_num_threads(2)
    nums = [a for a in sys.argv[1:] if not a.startswith('--')]
    pasos = int(nums[0]) if nums else 1_500_000
    n = int(nums[1]) if len(nums) > 1 else 8
    ruta = os.path.join(AQUI, 'modelos', 'ppo_acople.zip')
    continuar = '--continuar' in sys.argv and os.path.exists(ruta)
    # al continuar, otras semillas: mundos que aún no ha visto
    venv = VecMonitor(VecDarsena(n, semilla=1_000_000 if continuar else 1))
    if continuar:
        modelo = PPO.load(ruta, env=venv)
        print(f'continúa desde {ruta}', flush=True)
    else:
        modelo = PPO('MlpPolicy', venv, n_steps=512, batch_size=1024, n_epochs=10, gamma=0.995, gae_lambda=0.95,
                     learning_rate=3e-4, ent_coef=0.005, clip_range=0.2, policy_kwargs={'net_arch': [128, 128]}, seed=1, verbose=0)
    modelo.learn(total_timesteps=pasos, callback=Progreso(), reset_num_timesteps=not continuar)
    os.makedirs(os.path.join(AQUI, 'modelos'), exist_ok=True)
    modelo.save(ruta)
    print(f'política guardada en {ruta}', flush=True)
    venv.close()


if __name__ == '__main__':
    main()
