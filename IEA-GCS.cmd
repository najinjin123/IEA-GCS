@echo off
setlocal
cd /d "%~dp0"
set "PYTHON=python.exe"
if exist "%LocalAppData%\Programs\Python\Python313\python.exe" set "PYTHON=%LocalAppData%\Programs\Python\Python313\python.exe"
set "OPTION="
if /I "%~1"=="--check" set "OPTION=--check"
"%PYTHON%" "%~dp0IEA-GCS.pyw" %OPTION%
if not errorlevel 1 exit /b 0
echo Please check your Python 3.13 installation and the error above.
if not defined OPTION pause
exit /b 1
