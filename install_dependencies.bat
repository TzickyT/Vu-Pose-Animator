@echo off
cd /d "%~dp0"
py -3.12 -m pip install -r requirements.txt
if errorlevel 1 echo Installation failed. Install Python 3.12 with the launcher.
pause
