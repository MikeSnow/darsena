# Cómo contribuir

Ramas desde `main` (`fix/…`, `feat/…`), commits y títulos de PR con
[Conventional Commits](https://www.conventionalcommits.org/es/v1.0.0/). El título de la PR decide la versión
al fusionar (`feat` → minor, `fix` → patch, `!` → major, `chore`/`docs` → ninguna). Reglas completas en
[`CLAUDE.md`](CLAUDE.md).

Activa el hook que comprueba los commits: `git config core.hooksPath .githooks`
