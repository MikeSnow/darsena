"""Hito 17: PPO (Stable-Baselines3) que aprende la corrección residual de la marcha del Go2 en Dársena.

    npm run build:gym-go2
    .venv/Scripts/python ejemplos/rl/go2/entrenar.py --pasos 3000000 --entornos 8

Guarda el modelo (bench/go2/ppo.zip, con la normalización) y exporta los pesos a modelos/go2/politica.json, que
carga la marcha (MarchaGo2.politica) en Dársena: una red 50 → 64 → 64 → 12 con tanh.
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import VecMonitor, VecNormalize

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from go2_gym import RAIZ, VecGo2  # noqa: E402

torch.set_num_threads(2)


class Progreso(BaseCallback):
    def __init__(self):
        super().__init__()
        self.t0 = time.time()
        self.ultimo = 0

    def _on_step(self):
        if self.num_timesteps - self.ultimo >= 100_000:
            self.ultimo = self.num_timesteps
            ep = [e['r'] for e in self.model.ep_info_buffer]
            lg = [e['l'] for e in self.model.ep_info_buffer]
            print(f'{self.num_timesteps:>9} pasos · {time.time() - self.t0:6.0f} s · recompensa media {np.mean(ep) if ep else float("nan"):7.1f} · duración {np.mean(lg) if lg else 0:5.0f}', flush=True)
        return True


def exportar(modelo, norm, ruta):
    """Capas del actor (mlp_extractor.policy_net y action_net) y la normalización de la observación, a JSON."""
    capas = []
    for m in list(modelo.policy.mlp_extractor.policy_net) + [modelo.policy.action_net]:
        if isinstance(m, torch.nn.Linear):
            capas.append({'W': m.weight.detach().numpy().astype(float).round(6).tolist(), 'b': m.bias.detach().numpy().astype(float).round(6).tolist()})
    datos = {
        'capas': capas,
        'media': norm.obs_rms.mean.astype(float).round(6).tolist(),
        'desviacion': np.sqrt(norm.obs_rms.var + norm.epsilon).astype(float).round(6).tolist(),
        'recorte': float(norm.clip_obs),
    }
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, 'w', encoding='utf-8') as f:
        json.dump(datos, f)
    print(f'pesos: {ruta}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pasos', type=int, default=3_000_000)
    ap.add_argument('--entornos', type=int, default=8)
    ap.add_argument('--semilla', type=int, default=1)
    a = ap.parse_args()
    venv = VecNormalize(VecMonitor(VecGo2(a.entornos, semilla=a.semilla)), norm_obs=True, norm_reward=True, clip_obs=10.0)
    modelo = PPO('MlpPolicy', venv, n_steps=256, batch_size=2048, n_epochs=5, gamma=0.99, gae_lambda=0.95, learning_rate=3e-4,
                 clip_range=0.2, ent_coef=0.0, policy_kwargs={'net_arch': [64, 64], 'log_std_init': -1.0}, seed=a.semilla, verbose=0)
    modelo.learn(total_timesteps=a.pasos, callback=Progreso())
    os.makedirs(os.path.join(RAIZ, 'bench', 'go2'), exist_ok=True)
    modelo.save(os.path.join(RAIZ, 'bench', 'go2', 'ppo.zip'))
    venv.save(os.path.join(RAIZ, 'bench', 'go2', 'normalizacion.pkl'))
    exportar(modelo, venv, os.path.join(RAIZ, 'modelos', 'go2', 'politica.json'))
    venv.close()


if __name__ == '__main__':
    main()
