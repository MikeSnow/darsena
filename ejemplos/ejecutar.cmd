@echo off
rem Un solo comando desde Windows para cada ejemplo ROS 2 de Darsena:
rem   ejemplos\ejecutar.cmd latencia | imu | nav2 | nav2-ackermann | brazo | brazo-mallas | acople | acople-orbita | acople-real | acople-fallo | dos-cazas | control | ur5e | sensores | nav2-recarga | cubesat | servicio | ur5e-pick | ur5e-mover | crazyflie | pausa-nav2 | pausa-moveit | autodescripcion | espejo | ursim-conexion | ursim | go2 | turtlebot3 | estacion | inspeccion | paridad | lazo-1khz | lockstep
rem Arranca el puente (si no esta en marcha), Darsena sin interfaz con la escena adecuada y la parte ROS en WSL.
setlocal
cd /d "%~dp0.."
set EJEMPLO=%1
if "%EJEMPLO%"=="" (
  echo uso: ejemplos\ejecutar.cmd latencia ^| imu ^| nav2 ^| nav2-ackermann ^| brazo ^| brazo-mallas ^| acople ^| acople-orbita ^| acople-real ^| acople-fallo ^| dos-cazas ^| control ^| ur5e ^| sensores ^| nav2-recarga ^| cubesat ^| servicio ^| ur5e-pick ^| ur5e-mover ^| crazyflie ^| pausa-nav2 ^| pausa-moveit ^| autodescripcion ^| espejo ^| ursim-conexion ^| ursim ^| go2 ^| turtlebot3 ^| estacion ^| inspeccion ^| paridad ^| lazo-1khz ^| lockstep
  exit /b 2
)
rem hito 16: entorno:=real contra el URSim oficial (Docker en WSL), sin Darsena: ursim-conexion sin encenderlo
rem (driver, controladores y MoveIt planificando); ursim lo enciende, suelta los frenos y lo mueve (lo lanza el usuario)
if "%EJEMPLO%"=="ursim-conexion" goto ursim_conexion
if "%EJEMPLO%"=="ursim" goto ursim
set ESCENA=diferencial
if "%EJEMPLO%"=="nav2-ackermann" set ESCENA=ackermann
if "%EJEMPLO%"=="brazo" set ESCENA=brazo
if "%EJEMPLO%"=="brazo-mallas" set ESCENA=brazo_mallas
if "%EJEMPLO%"=="acople" set ESCENA=mesa_rpo
if "%EJEMPLO%"=="acople-orbita" set ESCENA=orbita_rpo
rem hito 7: orbita «de verdad» (J2, arrastre, Sol, propelente) sin fallos y con una valvula atascada
if "%EJEMPLO%"=="acople-real" set ESCENA=orbita_real
rem hito 13: el caza acopla en una maqueta de estacion en orbita real
if "%EJEMPLO%"=="estacion" set ESCENA=orbita_estacion
rem hito 13: inspeccion en orbita relativa natural (lockstep a 1 s: una orbita en un par de minutos)
if "%EJEMPLO%"=="inspeccion" set ESCENA=orbita_estacion
if "%EJEMPLO%"=="acople-fallo" set ESCENA=orbita_real
rem hito 10: dos cazas a la vez, cada uno en su espacio de nombres (/a y /b)
if "%EJEMPLO%"=="dos-cazas" set ESCENA=orbita_dos
rem hito 17 (deuda del 11): modo espejo en vivo; la mesa con un mundo aleatorizado hace de robot y el gemelo ajustado lo sigue
if "%EJEMPLO%"=="espejo" set ESCENA=mesa_rpo
set EXTRA=--duracion 900
if "%EJEMPLO%"=="espejo" set EXTRA=--duracion 900 --robot-simulado 8
if "%EJEMPLO%"=="espejo" call npm run gemelo -- --semilla 8
rem hito 6: ros2_control a 500 Hz y lazo cerrado a 1 kHz con medida de latencia
if "%EJEMPLO%"=="control" set ESCENA=brazo
if "%EJEMPLO%"=="control" set EXTRA=--duracion 900 --js-hz 500
if "%EJEMPLO%"=="lazo-1khz" set ESCENA=brazo
rem hito 12: el UR5e de MuJoCo Menagerie (biblioteca de modelos) con ros2_control
if "%EJEMPLO%"=="ur5e" set ESCENA=modelo:ur5e
if "%EJEMPLO%"=="ur5e" set EXTRA=--duracion 900 --js-hz 500
if "%EJEMPLO%"=="ur5e" call npm run modelo -- descargar ur5e
rem hito 15: mastil con sensores del catalogo (OS1-64, BMI088, ZED-F9P) y su contrato ROS
if "%EJEMPLO%"=="sensores" set ESCENA=modelo:mastil_sensores
if "%EJEMPLO%"=="paridad" set ESCENA=modelo:mastil_sensores
rem hito 14: recarga en caliente con Nav2 en marcha (sobre una copia del escenario de la habitacion)
if "%EJEMPLO%"=="nav2-recarga" copy /y escenarios\escena-diferencial.json bench\.recarga-nav2.json >nul
if "%EJEMPLO%"=="nav2-recarga" set EXTRA=--duracion 900 --escenario bench\.recarga-nav2.json
rem hito 13: CubeSat 3U con su software de vuelo en ROS (lockstep a 1 s: 2 orbitas en un par de minutos)
if "%EJEMPLO%"=="cubesat" set EXTRA=--duracion 11500 --modo lockstep --periodo 1 --escenario escenarios\cubesat-sol.json
rem hito 13: servicio en orbita (brazo en un satelite libre que captura otro que deriva)
if "%EJEMPLO%"=="servicio" set EXTRA=--duracion 900 --escenario escenarios\servicio-captura.json
if "%EJEMPLO%"=="inspeccion" set EXTRA=--duracion 6300 --modo lockstep --periodo 1
rem hito 13: UR5e con Robotiq y MoveIt 2, pick and place de 10 piezas
if "%EJEMPLO%"=="ur5e-pick" call npm run modelo -- descargar ur5e robotiq_2f85
if "%EJEMPLO%"=="ur5e-pick" set EXTRA=--duracion 1800 --js-hz 500 --escenario escenarios\ur5e-pick-place.json
if "%EJEMPLO%"=="ur5e-mover" call npm run modelo -- descargar ur5e robotiq_2f85
if "%EJEMPLO%"=="ur5e-mover" set EXTRA=--duracion 900 --js-hz 500 --escenario escenarios\ur5e-pick-place.json
rem hito 17: pausa y paso a paso desde ROS con MoveIt (el mismo escenario del UR5e) o con Nav2 (la habitacion)
if "%EJEMPLO%"=="pausa-moveit" set EXTRA=--duracion 900 --js-hz 500 --escenario escenarios\ur5e-pick-place.json
rem hito 13: Crazyflie con el autopiloto de su firmware, por puntos de paso
if "%EJEMPLO%"=="crazyflie" call npm run modelo -- descargar crazyflie
if "%EJEMPLO%"=="crazyflie" set EXTRA=--duracion 900 --escenario escenarios\crazyflie-puntos.json
rem hito 13: Unitree Go2 de pie y al trote con /cmd_vel
if "%EJEMPLO%"=="go2" call npm run modelo -- descargar go2
if "%EJEMPLO%"=="go2" set EXTRA=--duracion 900 --escenario escenarios\go2-marcha.json
rem hito 13: TurtleBot3 con Nav2 y SLAM en un almacen
if "%EJEMPLO%"=="turtlebot3" call npm run modelo -- descargar turtlebot3_burger
if "%EJEMPLO%"=="turtlebot3" set EXTRA=--duracion 900 --escenario escenarios\turtlebot3-almacen.json
rem hito 17: autodescripcion ROS generada de las fichas (la del TurtleBot3 en el almacen) y comprobada en vivo
if "%EJEMPLO%"=="autodescripcion" call npm run modelo -- descargar turtlebot3_burger
if "%EJEMPLO%"=="autodescripcion" call npm run modelo -- describir escenario:turtlebot3-almacen --salida bench\.autodescripcion.json
if "%EJEMPLO%"=="autodescripcion" set EXTRA=--duracion 900 --escenario escenarios\turtlebot3-almacen.json
if "%EJEMPLO%"=="lazo-1khz" set EXTRA=--duracion 70 --dt 0.001 --js-hz 1000 --informe bench\.lazo.json
if exist bench\.lazo.json del bench\.lazo.json

rem una sola simulacion a la vez: dos publicando /clock confunden a ROS
powershell -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"name='node.exe'\" | Where-Object { $_.CommandLine -match '(headless|espejo)\.mjs' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"
echo · puente ROS 2 en WSL
start "Darsena - puente" /min wsl -d Ubuntu-24.04 -- bash puente/arrancar_wsl.sh
if "%EJEMPLO%"=="latencia" goto latencia
if "%EJEMPLO%"=="lockstep" goto lockstep
echo · Darsena sin interfaz (escena %ESCENA%)
start "Darsena - simulacion" /min cmd /c npm run headless -- --escena %ESCENA% %EXTRA%
if "%EJEMPLO%"=="espejo" start "Darsena - gemelo" /min cmd /c "npm run espejo -- --parametros bench\gemelo\parametros.json --detalle > bench\.espejo_gemelo.log 2>&1"
echo · ejemplo %EJEMPLO%
wsl -d Ubuntu-24.04 -- bash ejemplos/ejecutar_wsl.sh %EJEMPLO%
set RES=%ERRORLEVEL%
if "%EJEMPLO%"=="lazo-1khz" call :lazo
echo · parando la simulacion
powershell -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"name='node.exe'\" | Where-Object { $_.CommandLine -match '(headless|espejo)\.mjs' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"
exit /b %RES%

:lazo
rem espera a que la simulacion termine (70 s simulados) y escriba su informe, y lo comprueba
echo · esperando el informe del lazo
for /l %%i in (1,1,60) do if not exist bench\.lazo.json powershell -NoProfile -Command "Start-Sleep 1"
if not exist bench\.lazo.json (echo ERROR: no hay informe del lazo & set RES=1 & goto :eof)
node ejemplos\lazo\comprobar.mjs bench\.lazo.json
if errorlevel 1 set RES=1
goto :eof

:lockstep
rem hito 6: la misma simulacion dos veces en lockstep con el controlador C++ de ROS en el lazo: misma huella
echo · controlador darsena_lazo en ROS 2
start "Darsena - controlador" /min wsl -d Ubuntu-24.04 -- bash -c "set +u; source /opt/ros/jazzy/setup.bash; source ~/darsena_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp; exec ros2 run darsena_lazo lazo 300"
call npm run build:headless
node ejemplos\lockstep\repetir.mjs 5
set RES=%ERRORLEVEL%
wsl -d Ubuntu-24.04 -- pkill -f darsena_lazo/lazo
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
:ursim_conexion
wsl -d Ubuntu-24.04 -- bash ejemplos/ur5e/ursim_conexion.sh
exit /b %ERRORLEVEL%
:ursim
wsl -d Ubuntu-24.04 -- bash ejemplos/ur5e/ursim.sh
exit /b %ERRORLEVEL%
