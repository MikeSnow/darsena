"""Publica la versión web en GitHub Pages del repo público de releases (rama gh-pages):
https://mikesnow.github.io/darsena-releases/

Es la misma compilación que va dentro del APK (Vite con rutas relativas). El progreso se guarda en el
navegador de cada usuario (localStorage): no hay servidor ni datos personales.

Idempotente: la web publicada lleva atalaya-web.json con la versión y la huella de la compilación; si
coinciden con las de aquí no sube nada. Cuando publica escribe «atalaya: publicado». Lo usa el release de
Atalaya ([[release.after]]) y se puede lanzar a mano.

Token: ATALAYA_PUBLISH_TOKEN (fine-grained, Contents: read and write en el repo de releases) o GH_TOKEN.
Uso: python -I tools/publicar_web.py [--dry-run] [--no-build]
"""
from __future__ import annotations

import base64
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import urllib.error
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
APP = ROOT
DIST = os.path.join(APP, "dist")
REPO = "MikeSnow/darsena-releases"
BRANCH = "gh-pages"
STAMP = "atalaya-web.json"
API = "https://api.github.com"


def published_stamp(token: str | None) -> dict:
    headers = {"Accept": "application/vnd.github.raw", "User-Agent": "darsena-publicar-web"}
    if token:
        headers["Authorization"] = f"Bearer {token}"
    url = f"{API}/repos/{REPO}/contents/{STAMP}?ref={BRANCH}"
    try:
        with urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=30) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        if e.code == 404:
            return {}
        raise SystemExit(f"GitHub: {e.code} al leer la web publicada")


def fingerprint(folder: str) -> str:
    h = hashlib.sha256()
    for base, _, files in sorted(os.walk(folder)):
        for f in sorted(files):
            p = os.path.join(base, f)
            h.update(os.path.relpath(p, folder).replace(os.sep, "/").encode())
            with open(p, "rb") as fh:
                h.update(fh.read())
    return h.hexdigest()[:16]


def git(*args: str, cwd: str, token: str | None = None) -> None:
    env = dict(os.environ)
    if token:
        # cabecera solo para este comando y por el entorno: el token no va en la URL, ni en .git/config,
        # ni en la línea de órdenes (que se ve en la lista de procesos)
        basic = base64.b64encode(f"x-access-token:{token}".encode()).decode()
        env.update(GIT_CONFIG_COUNT="1", GIT_CONFIG_KEY_0="http.https://github.com/.extraheader",
                   GIT_CONFIG_VALUE_0=f"AUTHORIZATION: basic {basic}")
    out = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True, env=env)
    if out.returncode != 0:
        raise SystemExit(f"git {args[0]} ha fallado: {out.stderr.strip()[-500:]}")


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    dry = "--dry-run" in sys.argv
    token = os.environ.get("ATALAYA_PUBLISH_TOKEN") or os.environ.get("GH_TOKEN")
    version = json.load(open(os.path.join(APP, "package.json"), encoding="utf-8"))["version"]
    owner, name = REPO.split("/")
    url = f"https://{owner.lower()}.github.io/{name}/"

    if "--no-build" not in sys.argv:
        npm = "npm.cmd" if os.name == "nt" else "npm"
        subprocess.run([npm, "run", "build"], cwd=APP, check=True, stdout=subprocess.DEVNULL)
    if not os.path.exists(os.path.join(DIST, "index.html")):
        raise SystemExit("Falta dist/index.html: compila la web primero")
    stamp = {"version": version, "fingerprint": fingerprint(DIST)}

    current = published_stamp(token)
    if current == stamp:
        print(f"La web {version} · {stamp['fingerprint']} ya está publicada en {url}: nada que hacer.")
        return 0
    print(f"Web publicada: {current or '(ninguna)'} · aquí: {stamp}")
    if dry:
        print("--dry-run: no se sube nada.")
        return 0
    if not token:
        print("Hay una web nueva sin publicar y falta ATALAYA_PUBLISH_TOKEN (o GH_TOKEN).")
        return 1

    site = tempfile.mkdtemp(prefix="darsena-web-")
    try:
        shutil.copytree(DIST, site, dirs_exist_ok=True)
        open(os.path.join(site, ".nojekyll"), "w").close()
        with open(os.path.join(site, STAMP), "w", encoding="utf-8") as fh:
            json.dump(stamp, fh, ensure_ascii=False)
        # una sola versión en la rama (sin historial): la web no crece con cada publicación
        git("init", "-q", "-b", BRANCH, cwd=site)
        git("add", "-A", cwd=site)
        git("-c", "user.name=atalaya[bot]", "-c", "user.email=41898282+github-actions[bot]@users.noreply.github.com",
            "commit", "-q", "-m", f"chore(web): {version} · {stamp['fingerprint']}", cwd=site)
        git("push", "-q", "-f", f"https://github.com/{REPO}.git", f"HEAD:{BRANCH}", cwd=site, token=token)
    finally:
        shutil.rmtree(site, ignore_errors=True)
    print(f"Web publicada en {url}")
    print("atalaya: publicado")
    return 0


if __name__ == "__main__":
    sys.exit(main())
