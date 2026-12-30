@echo off
cd /d "%~dp0"
py -3.12 pose_animator.py
if errorlevel 1 (
  echo.
  echo The program stopped because of the error shown above.
  echo If the "py" command itself was not found, install Python 3.12.
  pause
)
