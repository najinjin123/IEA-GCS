@echo off
setlocal EnableExtensions DisableDelayedExpansion
title IEA GCS - ELRS bench test
cd /d "%~dp0" || exit /b 1
call IEA-GCS.cmd --rp3
if errorlevel 1 (
    pause
    exit /b 1
)
exit /b 0
