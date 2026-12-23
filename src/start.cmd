@echo off
setlocal
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" goto check
python -m venv .venv
if errorlevel 1 goto failed
:check
".venv\Scripts\python.exe" -c "from PySide6.QtWidgets import QApplication; from pymavlink.dialects.v20 import common; from serial.tools import list_ports" >nul 2>&1
if not errorlevel 1 goto run
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements.txt
if errorlevel 1 goto failed
:run
".venv\Scripts\python.exe" app.py
if not errorlevel 1 exit /b 0
:failed
echo Check Python 3.13, package installation and the error message above.
pause
exit /b 1
