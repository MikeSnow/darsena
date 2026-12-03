"""Hito 8: rendimiento y repetibilidad del entorno Gymnasium de Dársena.

  .venv/Scripts/python ejemplos/rl/medir.py
Mide pasos/s con 1 y con 8 entornos en paralelo (criterio: ≥ 8× uno solo, menos un 20 %) y comprueba que la
misma semilla con las mismas acciones da la misma trayectoria bit a bit. Sale con 1 si algo no se cumple.
"""
import sys
import time

import numpy as np

from darsena_gym import DarsenaAcople, VecDarsena

PASOS = 3000


def una():
    env = DarsenaAcople(semilla=1)
    env.reset()
    rng = np.random.default_rng(0)
    t0 = time.perf_counter()
    for _ in range(PASOS):
        _, _, term, trunc, _ = env.step(int(rng.integers(27)))
        if term or trunc:
            env.reset()
    hz = PASOS / (time.perf_counter() - t0)
    env.close()
    return hz


def varias(n):
    venv = VecDarsena(n, semilla=1)
    venv.reset()
    rng = np.random.default_rng(0)
    t0 = time.perf_counter()
    for _ in range(PASOS // 2):
        venv.step(rng.integers(27, size=n))
    hz = n * (PASOS // 2) / (time.perf_counter() - t0)
    venv.close()
    return hz


def trayectoria(semilla):
    env = DarsenaAcople(semilla=semilla)
    obs, _ = env.reset()
    rng = np.random.default_rng(42)
    tray = [obs]
    for _ in range(200):
        obs, r, term, trunc, _ = env.step(int(rng.integers(27)))
        tray.append(np.append(obs, r))
        if term or trunc:
            break
    env.close()
    return tray


def main():
    h1 = una()
    h8 = varias(8)
    print(f'1 entorno: {h1:.0f} pasos/s · 8 entornos: {h8:.0f} pasos/s ({h8 / h1:.1f}×) · cada paso son 0,1 s simulados (50 de física)')
    a, b, c = trayectoria(5), trayectoria(5), trayectoria(6)
    igual = len(a) == len(b) and all(np.array_equal(x, y) for x, y in zip(a, b))
    distinta = len(a) != len(c) or any(not np.array_equal(x, y) for x, y in zip(a, c))
    print(f'misma semilla, misma trayectoria bit a bit: {"sí" if igual else "NO"} · otra semilla, otra: {"sí" if distinta else "NO"}')
    ok = h8 >= 0.8 * 8 * h1 and igual and distinta
    print('✓ criterios del entorno cumplidos' if ok else '✗ algún criterio no se cumple')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
