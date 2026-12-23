@echo off
setlocal EnableExtensions DisableDelayedExpansion
title IEA GCS - Inha University SITL
set "GCS=%~dp0."
if not exist "%GCS%\IEA-GCS.cmd" goto missing
if not exist "%GCS%\IEA-GCS.pyw" goto missing
if not exist "%GCS%\sitl\stage.py" goto missing
if not exist "%GCS%\sitl\iea-x.json" goto missing
if not exist "%GCS%\sitl\iea.parm" goto missing
if not exist "%GCS%\src\airframe.py" goto missing
cd /d "%GCS%" || goto missing
set "WSLEXE=%SystemRoot%\System32\wsl.exe"
if not exist "%WSLEXE%" goto missing
if /i "%~1"=="--check" goto check
echo IEA GCS - Inha University, Incheon / SITL TCP 5762
echo IEA Quad X - press 4 in GCS to compare the running SITL parameters.
echo New sessions start at 37.44941 N, 126.65343 E, 20 m AMSL, north.
echo Keep this terminal open while using the simulator. Press Ctrl+C here to stop it.
start "IEA GCS" "%ComSpec%" /d /c IEA-GCS.cmd
if errorlevel 1 goto failed
"%WSLEXE%" -d Ubuntu-24.04 --cd "%GCS%" --exec /bin/bash -lc "if pgrep -x arducopter >/dev/null; then echo 'Existing SITL kept. Land and disarm before stopping it to use the new model.'; exit 0; fi; source ~/venv-ardupilot/bin/activate && simdir=$(python3 -B ./sitl/stage.py) && cd ~/ardupilot/ArduCopter && exec ../Tools/autotest/sim_vehicle.py -v ArduCopter -f X --model X:iea-x.json --use-dir=$simdir --add-param-file=$simdir/iea.parm --custom-location=37.44941,126.65343,20,0 --map --console"
if errorlevel 1 goto failed
exit /b 0
:check
echo Windows check only. No Linux process will be started.
echo "%GCS%"
call IEA-GCS.cmd --check
exit /b %errorlevel%
:missing
echo Check the WSL installation and the extracted GCS folder:
echo "%GCS%"
goto failed
:failed
echo Launch failed. See the message above. No installation or reset was attempted by this launcher.
pause
exit /b 1
