@echo off
rem Darsena local: compila la web y la sirve en http://localhost:5190 con aislamiento (COOP/COEP),
rem que permite el bucle de tiempo real preciso y MuJoCo multihilo. Abre el navegador.
rem   darsena.cmd [--puerto 5190] [--sin-navegador] [--gpu-integrada]
setlocal
cd /d "%~dp0"
if not exist node_modules (
  echo ?? instalando dependencias
  call npm ci --no-audit --no-fund || exit /b 1
)
call npm run local -- %*
