@echo off
rem Doble clic: arranca el puente ROS 2 de Darsena dentro de WSL (Ubuntu 24.04).
rem WSL reenvia localhost, asi que el navegador de Windows llega a ws://localhost:10000 sin configurar nada.
cd /d "%~dp0"
wsl -d Ubuntu-24.04 -- bash -lc "cd \"$(wslpath '%~dp0')\" && bash arrancar_wsl.sh"
pause
