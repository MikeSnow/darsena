// URL del puente (solo Node: modo sin interfaz y servidor local). Normalmente ws://localhost:10000, pero WSL a
// veces deja de reenviar localhost a Windows (se ha visto a mitad de sesión, sin reiniciar nada): entonces se usa la
// IP de la máquina virtual de WSL, que sigue funcionando porque zenohd escucha en todas sus interfaces.
import { execFile } from 'node:child_process';
import { createConnection } from 'node:net';

const DISTRO = 'Ubuntu-24.04';

export function puertoAbierto(host: string, puerto: number, ms = 500): Promise<boolean> {
  return new Promise((ok) => {
    const s = createConnection({ host, port: puerto });
    const fin = (v: boolean) => {
      s.destroy();
      ok(v);
    };
    s.setTimeout(ms, () => fin(false));
    s.once('connect', () => fin(true));
    s.once('error', () => fin(false));
  });
}

/** IP de la máquina virtual de WSL, o null (no es Windows, no hay WSL…). */
export function ipWsl(): Promise<string | null> {
  if (process.platform !== 'win32') return Promise.resolve(null);
  return new Promise((ok) =>
    execFile('wsl', ['-d', DISTRO, '--', 'hostname', '-I'], { timeout: 8000, windowsHide: true }, (e, out) => {
      const ip = String(out ?? '').trim().split(/\s+/)[0];
      ok(!e && /^\d+\.\d+\.\d+\.\d+$/.test(ip) ? ip : null);
    }),
  );
}

/** URL del puente que de verdad responde: localhost si va; si no, la IP de WSL; si nada, la de localhost. */
export async function urlPuente(puerto = 10000): Promise<string> {
  if (await puertoAbierto('127.0.0.1', puerto)) return `ws://localhost:${puerto}`;
  const ip = await ipWsl();
  if (ip && (await puertoAbierto(ip, puerto))) return `ws://${ip}:${puerto}`;
  return `ws://localhost:${puerto}`;
}
