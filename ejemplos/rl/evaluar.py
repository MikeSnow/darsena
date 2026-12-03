"""Hito 8: evalúa la política de PPO en 100 episodios aleatorizados que no ha visto (semillas 100 000…).

  .venv/Scripts/python ejemplos/rl/evaluar.py [episodios=100] [modelo=ejemplos/rl/modelos/ppo_acople.zip]
Criterio del hito: acopla en ≥ 90 % de los episodios. Para comparar, el guiado PD clásico (acoplar.py) en los
mismos mundos: npm run montecarlo -- --escena mesa_rpo --semilla 100000 --n 100 --limite 30
"""
import os
import sys

import numpy as np
from stable_baselines3 import PPO

from darsena_gym import DarsenaAcople

AQUI = os.path.dirname(os.path.abspath(__file__))


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    ruta = sys.argv[2] if len(sys.argv) > 2 else os.path.join(AQUI, 'modelos', 'ppo_acople.zip')
    modelo = PPO.load(ruta)
    env = DarsenaAcople(semilla=100_000)
    acoplados, tiempos, dvs, choques = 0, [], [], 0
    fallos = []
    for k in range(n):
        semilla = 100_000 + k
        obs, _ = env.reset(seed=semilla)
        pasos = 0
        while True:
            accion, _ = modelo.predict(obs, deterministic=True)
            obs, _, term, trunc, info = env.step(int(accion))
            pasos += 1
            if term or trunc:
                break
        if info.get('acoplado'):
            acoplados += 1
            tiempos.append(pasos * 0.1)
            dvs.append(info['dv'])
        else:
            choques += 1 if info.get('choque') else 0
            fallos.append(semilla)
    env.close()
    tasa = 100 * acoplados / n
    print(f'acopla {acoplados}/{n} ({tasa:.1f} %) · choques {choques} · tiempo mediano {np.median(tiempos):.1f} s · Δv mediano {np.median(dvs):.3f} m/s')
    if fallos:
        print(f'sin acoplar: semillas {fallos[:20]}{" …" if len(fallos) > 20 else ""}')
    print('✓ criterio del hito (≥ 90 %) cumplido' if tasa >= 90 else '✗ por debajo del 90 %')
    sys.exit(0 if tasa >= 90 else 1)


if __name__ == '__main__':
    main()
