@echo off
rem Build the simulator and fly: starts azos_sitl and opens the ground station in the browser.
rem Needs gcc and GNU make on the PATH (MinGW-w64 or MSYS2). Extra arguments go to azos_sitl:
rem   run.bat --reset hover        start in a hover at 30 m
rem   run.bat --reset cruise       start in cruise at 300 m, 40 m/s
rem   run.bat --port 8081          use another port
setlocal
cd /d "%~dp0"
set MAKE=make
where make >nul 2>nul || set MAKE=mingw32-make
where %MAKE% >nul 2>nul
if errorlevel 1 (
  echo GNU make was not found. Install MinGW-w64 or MSYS2 with gcc and make, or use WSL and ./run.sh
  exit /b 1
)
%MAKE% sitl
if errorlevel 1 exit /b 1
build\azos_sitl.exe --open %*
