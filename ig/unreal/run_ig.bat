@echo off
rem AZOS image generator: start the packaged build (build.ps1) or, without one, the project in the
rem editor's game mode. Extra arguments come first and win (e.g. -CigiPort=47101 -NoAudio -ResX=1920 -ResY=1080);
rem the CIGI port defaults to 47100 (Config/DefaultGame.ini).
rem -AzosMonitor=<n> puts it borderless full screen on monitor n (numbered as the AZOS app numbers
rem them, by their Windows device names \\.\DISPLAY1, \\.\DISPLAY2, ...; the log lists them). No console window: the log is in the user folder's Saved\Logs\AzosIG.log
rem (add -log for a console).
rem Then start the simulator with:  azos_sitl --ig 127.0.0.1:47100
setlocal
set "HERE=%~dp0"
set "REPO=%HERE%..\.."
if not defined AZOS_IG_PACKAGE set "AZOS_IG_PACKAGE=D:\AzosIG\package"
if not defined AZOS_UE_DIR set "AZOS_UE_DIR=D:\Epic Games\UE_5.8"
if not defined AZOS_WORK_DIR set "AZOS_WORK_DIR=D:\AzosIG"
rem engine caches on the work drive (see setup.ps1)
if not defined UE-LocalDataCachePath set "UE-LocalDataCachePath=%AZOS_WORK_DIR%\DDC"
if not defined UE-ZenDataPath set "UE-ZenDataPath=%AZOS_WORK_DIR%\Zen"
set "ARGS=-AzosConfig="%REPO%\groundstation\local_config.json" -windowed -ResX=1600 -ResY=900"
rem the IG's own caches on the work drive too (Cesium's request cache, next to the project otherwise,
rem and the web browser's, in %LOCALAPPDATA% otherwise): -userdir moves them; with the junctions of
rem setup.ps1, Saved and Intermediate stay where they are
set "USERDIR="
if exist "%AZOS_WORK_DIR%\project\" set "USERDIR=-userdir="%AZOS_WORK_DIR%\project""

if exist "%AZOS_IG_PACKAGE%\Windows\AzosIG.exe" (
    start "" "%AZOS_IG_PACKAGE%\Windows\AzosIG.exe" %* %ARGS% -userdir="%AZOS_IG_PACKAGE%\user"
    goto :eof
)
if exist "%AZOS_UE_DIR%\Engine\Binaries\Win64\UnrealEditor.exe" (
    start "" "%AZOS_UE_DIR%\Engine\Binaries\Win64\UnrealEditor.exe" "%HERE%AzosIG\AzosIG.uproject" -game %* %ARGS% %USERDIR%
    goto :eof
)
echo No packaged IG in %AZOS_IG_PACKAGE% and no Unreal Engine in %AZOS_UE_DIR%.
echo Run ig\unreal\setup.ps1 (and build.ps1), or set AZOS_UE_DIR / AZOS_IG_PACKAGE.
exit /b 1
