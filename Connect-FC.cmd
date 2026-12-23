@echo off
setlocal EnableExtensions DisableDelayedExpansion
title IEA GCS - USB FC monitor
cd /d "%~dp0" || exit /b 1
call IEA-GCS.cmd --fc
exit /b %errorlevel%
