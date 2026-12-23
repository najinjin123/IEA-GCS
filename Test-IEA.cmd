@echo off
setlocal EnableExtensions DisableDelayedExpansion
title IEA GCS - SITL 3 m comparison
set "GCS=%~dp0."
cd /d "%GCS%" || exit /b 1
echo IEA Quad X / isolated SITL only / previous and candidate profiles
echo Results: "%GCS%\test-results"
"%SystemRoot%\System32\wsl.exe" -d Ubuntu-24.04 --cd "%GCS%" --exec /bin/bash -lc "source ~/venv-ardupilot/bin/activate && exec python3 -B -u ./sitl/compare.py"
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" echo Check the messages and summary.json if present.
pause
exit /b %RC%
