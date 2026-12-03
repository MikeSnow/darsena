---
name: atalaya-nueva-app
description: Integra el repo actual en Atalaya (vigilancia diaria, issues, agente, versiones y dashboard) con tools/nueva_app.py. Úsala cuando pidan «añade/integra/da de alta esta app en Atalaya», «que Atalaya vigile este proyecto» o «prepara las versiones automáticas».
---

# Dar de alta este repo en Atalaya

Atalaya (repo privado `MikeSnow/atalaya`) vigila cada app a diario, abre issues cuando algo falla, un agente
propone arreglos en PR y, al pulsar «Publicar», saca la versión firmada. Esta skill lo deja todo preparado con
`tools/nueva_app.py`. Textos cortos y factuales; commits y PR con las normas de `CLAUDE.md`.

## 0. ¿Qué repo?

- Si la sesión está en el repo de la app: ese (`--dir .`).
- Si está en otro (p. ej. en Atalaya) y te dan `usuario/repo`: clónalo en una carpeta temporal
  (`gh repo clone usuario/repo <tmp>`) y usa `--dir <tmp>`. Así se puede dar de alta un repo nuevo que aún no
  tiene esta skill.

## 1. Localiza Atalaya y las normas

- Atalaya: `$ATALAYA_HOME` si existe; si no, `~/gestionApps` o `~/atalaya` (la que tenga `tools/nueva_app.py`).
  Si no hay clon: `gh repo clone MikeSnow/atalaya ~/atalaya`.
- Normas: `$ATALAYA_NORMAS`, o `normas/` junto a Atalaya. Si no hay: `gh repo clone MikeSnow/normas <esa ruta>`.
- Python 3.11+ y `gh` autenticado (`gh auth status`).

## 2. Averigua los datos (pregunta solo lo que no se pueda deducir)

| Dato | De dónde |
|---|---|
| `--repo` | `git remote get-url origin` → `usuario/repo` |
| `--id` | minúsculas, números, `-`, `_` (p. ej. el nombre del repo) |
| `--name` | nombre visible de la app (pregúntalo si no está claro en el README) |
| `--tipo` | `android` (Flutter/Gradle/`build.sh` con APK), `windows` (.exe), `linux` (binario), `web` (solo web) o `ninguno` (solo vigilar). Si compila para Windows y Linux, usa `windows` y añade luego el `[[release.build]]` de Linux (`templates/release/linux.toml`) |
| `--test` | el comando de pruebas del proyecto (`npm test`, `pytest -q`, `flutter test`…) |
| `--releases` | solo si las versiones van a otro repo público (p. ej. `usuario/app-releases`); si no, déjalo vacío |
| `--web` | solo si tiene web pública (URL https) |

Comprueba que el árbol está limpio (`git status`): `--pr` lo exige.

## 3. Ejecuta

```sh
python <atalaya>/tools/nueva_app.py --dir . --id <id> --name "<nombre>" --repo <usuario/repo> \
       --tipo <tipo> --test "<comando>" --pr
```

Hace: `atalaya.toml` + workflows (en repos públicos, de `MikeSnow/atalaya-ci`), normas comunes, etiquetas,
environment `release` solo para `main`, borrar ramas al fusionar, alta en `apps.toml` del dashboard y una PR
`chore: integra Atalaya`.

**Secretos:** nunca los pidas ni los escribas en el chat. Si hacen falta (Telegram, token de publicación, firma),
dile a la persona que lo ejecute ella con `! python <atalaya>/tools/nueva_app.py … --secretos` (los pide ocultos).

## 4. Ajusta `atalaya.toml` en la misma rama

El `[release]` del tipo elegido es un ejemplo: cámbialo a lo real del proyecto y haz commit
(`ci: ajusta atalaya.toml`):
- `[[release.version]]`: el fichero y el patrón exactos donde está la versión (`{version}`, `{code}` para Android).
- `[[release.build]]`: los comandos reales de compilación; `runs-on = "windows-latest"` solo para lo que se
  compile en Windows (macOS no); `artifacts` con los ficheros que salen.
- `[[setup]]` / `[[checks]]`: lo que necesita para instalar y probar.
- Android: `apk_cert_sha256` con el SHA-256 del certificado (`apksigner verify --print-certs app.apk`).

Valida: `PYTHONPATH=<atalaya>/core python -m atalaya validate --config atalaya.toml`.

## 5. Lo que queda (díselo a la persona, en una lista corta)

- Fusionar la PR `chore: integra Atalaya` cuando su CI esté en verde («sin versión»).
- Si el repo es público y se acaban de cambiar los workflows de Atalaya: `python -I <atalaya>/tools/publicar_ci.py`.
- Añadir el repo a la rutina del agente (fuentes y lista de repos del prompt: `docs/agente.md` de Atalaya).
- Secretos con `--secretos` si publica versiones o usa Telegram.
