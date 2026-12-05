@echo off
rem Darsena local: compila la web y la sirve en http://localhost:5190 con aislamiento (COOP/COEP),
rem que permite el bucle de tiempo real preciso y MuJoCo multihilo. Abre el navegador.
rem   darsena.cmd [--puerto 5190] [--sin-navegador] [--gpu-integrada]
rem La primera vez instala las dependencias (unos minutos); los modelos de terceros se descargan al usarlos.
setlocal
cd /d "%~dp0"
where node >nul 2>nul
if errorlevel 1 (
  echo.
  echo  Darsena necesita Node.js 22 o posterior: https://nodejs.org ^(la version LTS^).
  echo  Instalalo, cierra esta ventana y vuelve a abrir darsena.cmd.
  echo.
  pause
  exit /b 1
)
for /f "tokens=1 delims=." %%v in ('node -p "process.versions.node"') do set NODEMAYOR=%%v
if %NODEMAYOR% LSS 22 (
  echo  Darsena necesita Node.js 22 o posterior; tienes la %NODEMAYOR%. Actualizalo desde https://nodejs.org
  pause
  exit /b 1
)
if not exist node_modules (
  echo · instalando dependencias ^(solo la primera vez^)
  call npm ci --no-audit --no-fund || (pause & exit /b 1)
)
call npm run local -- %*
if errorlevel 1 pause
