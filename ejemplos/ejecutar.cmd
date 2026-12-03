@echo off
rem Un solo comando desde Windows para cada ejemplo ROS 2 de Darsena:
rem   ejemplos\ejecutar.cmd latencia | imu | nav2 | nav2-ackermann | brazo | acople | acople-orbita
rem Arranca el puente (si no esta en marcha), Darsena sin interfaz con la escena adecuada y la parte ROS en WSL.
setlocal
cd /d "%~dp0.."
set EJEMPLO=%1
if "%EJEMPLO%"=="" (
  echo uso: ejemplos\ejecutar.cmd latencia ^| imu ^| nav2 ^| nav2-ackermann ^| brazo ^| acople ^| acople-orbita
  exit /b 2
)
set ESCENA=diferencial
if "%EJEMPLO%"=="nav2-ackermann" set ESCENA=ackermann
if "%EJEMPLO%"=="brazo" set ESCENA=brazo
if "%EJEMPLO%"=="acople" set ESCENA=mesa_rpo
if "%EJEMPLO%"=="acople-orbita" set ESCENA=orbita_rpo

rem una sola simulacion a la vez: dos publicando /clock confunden a ROS
powershell -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"name='node.exe'\" | Where-Object { $_.CommandLine -match 'headless\.mjs' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"
echo · puente ROS 2 en WSL
start "Darsena - puente" /min wsl -d Ubuntu-24.04 -- bash puente/arrancar_wsl.sh
if "%EJEMPLO%"=="latencia" goto latencia
echo · Darsena sin interfaz (escena %ESCENA%)
start "Darsena - simulacion" /min cmd /c npm run headless -- --escena %ESCENA% --duracion 900
echo · ejemplo %EJEMPLO%
wsl -d Ubuntu-24.04 -- bash ejemplos/ejecutar_wsl.sh %EJEMPLO%
set RES=%ERRORLEVEL%
echo · parando la simulacion
powershell -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"name='node.exe'\" | Where-Object { $_.CommandLine -match 'headless\.mjs' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"
exit /b %RES%

:latencia
rem hito 0: ida y vuelta navegador (Node) - zenohd - nodo ROS de eco - zenohd - Node, 200 mensajes
echo · nodo de eco en ROS 2
start "Darsena - eco" /min wsl -d Ubuntu-24.04 -- bash -c "set +u; source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp; exec python3 ejemplos/eco.py"
echo · midiendo la latencia
call npm run e2e
set RES=%ERRORLEVEL%
wsl -d Ubuntu-24.04 -- pkill -f ejemplos/eco.py
exit /b %RES%
