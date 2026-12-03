<!-- normas v4: bloque gestionado por MikeSnow/normas (aplicar.py); no lo edites aquí -->
# Reglas de trabajo (personas, sesiones de Claude y agentes)

Iguales en todos los proyectos. Las gestiona `MikeSnow/normas`: no edites este bloque aquí, cámbialo allí.

- **Ramas:** nunca trabajes en `main`. Rama desde `main` actualizado (`git pull --rebase`):
  `fix/<tema>`, `feat/<tema>`, `chore/<tema>`… (agentes: `agente/issue-<N>`). Una cosa por rama.
- **Commits:** Conventional Commits en español, `tipo(alcance): descripción` (minúscula, imperativo, sin
  punto, ≤ 72 caracteres). Cuerpo opcional de hasta 3 viñetas de una línea. Sin párrafos ni razonamientos.
  Tipos: `feat`, `fix`, `perf`, `data`, `revert`, `chore`, `docs`, `ci`, `build`, `test`, `refactor`, `style`.
- **Versión:** la decide el título de la PR: `feat` → minor · `fix`/`perf`/`data`/`revert` → patch ·
  `tipo!` o `BREAKING CHANGE:` → major · el resto → ninguna. No cambies números de versión a mano.
- **PR:** título con el mismo formato (es la nota pública de la versión: que lo entienda un usuario).
  Cuerpo: `Closes #N` si aplica, **Causa**, **Cambio**, **Pruebas**, una línea cada uno.
  Solo se fusiona con la CI en verde, con merge commit (no squash).
- **Issues:** cortas. Fallo: qué pasa, cómo reproducirlo, qué se esperaba. Mejora: qué falta, para qué, dónde.
- **Textos:** cortos y factuales. Nada de narrar lo que se piensa.
- **Secretos:** nunca en el repo ni en el chat (claves, tokens, `.env`, `.jks`, contraseñas).
- **Delicado:** `.github/`, `atalaya.toml` y las claves de firma solo se tocan si la tarea es justo eso.
- **Privacidad:** commits con el correo privado de GitHub (`…@users.noreply.github.com`); nada de rutas con
  tu usuario del sistema ni datos personales en el repo.
- **Pruebas:** ejecútalas antes de abrir la PR.
<!-- /normas -->

## Este repo (Dársena)
- Simulador web: `npm test` (física frente a soluciones analíticas, estadística de sensores, CDR, repetición), `npx tsc -p .` y `npm run build`.
- La física debe seguir siendo determinista: nada de `Math.random` ni del reloj del navegador dentro de `src/core/` (usa `Rng` y el tiempo de simulación).
- Cada sensor nuevo lleva su modelo de error documentado y un test estadístico.
- Repo público: sin datos personales (lo vigila `.githooks/pre-commit`).
