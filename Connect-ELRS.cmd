@echo off
setlocal EnableExtensions DisableDelayedExpansion
title IEA GCS - ELRS USB diagnostics
cd /d "%~dp0" || exit /b 1
call IEA-GCS.cmd --elrs
exit /b %errorlevel%
