<!-- normas v4: bloque gestionado por MikeSnow/normas (aplicar.py); no lo edites aquí -->
# Cómo contribuir

1. Rama desde `main` actualizado: `fix/…`, `feat/…`, `chore/…`.
2. Commits y título de la PR con [Conventional Commits](https://www.conventionalcommits.org/es/v1.0.0/):
   `tipo(alcance): descripción`. El título decide la versión: `feat` → minor, `fix` → patch, `!` → major,
   `chore`/`docs`/`ci`… → ninguna.
3. PR con **Causa**, **Cambio** y **Pruebas** (la plantilla los trae). Se fusiona con la CI en verde.

El hook `.githooks/commit-msg` rechaza los commits sin formato. Actívalo una vez por clon:
`git config core.hooksPath .githooks` (o instala el global: `MikeSnow/normas`, `global/instalar.sh`).

Reglas completas en [`CLAUDE.md`](CLAUDE.md).
<!-- /normas -->
