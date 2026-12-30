@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title Pose Animator FINAL - Standalone EXE Builder

echo ============================================================
echo   Pose Animator FINAL - standalone Windows EXE build
echo   Photo to Pose / MediaPipe is bundled into the EXE.
echo   Builder uses Python 3.12 automatically.
echo ============================================================
echo.

set "PY312="

REM Prefer an already installed Python 3.12.
py -3.12 -c "import sys; print(sys.executable)" > "%TEMP%\pose_animator_py312.txt" 2>nul
if not errorlevel 1 set /p PY312=<"%TEMP%\pose_animator_py312.txt"
del "%TEMP%\pose_animator_py312.txt" >nul 2>&1

if not defined PY312 if exist "%LocalAppData%\Programs\Python\Python312\python.exe" set "PY312=%LocalAppData%\Programs\Python\Python312\python.exe"

REM If Python 3.12 is missing, install the official 64-bit per-user build.
if not defined PY312 (
    echo Python 3.12 was not found. Installing the official Python 3.12 build...
    echo This is only needed on the PC that BUILDS Pose Animator.
    set "PYINSTALLER=%TEMP%\python-3.12.10-amd64.exe"
    powershell -NoProfile -ExecutionPolicy Bypass -Command "$ErrorActionPreference='Stop'; Invoke-WebRequest -Uri 'https://www.python.org/ftp/python/3.12.10/python-3.12.10-amd64.exe' -OutFile '%TEMP%\python-3.12.10-amd64.exe'"
    if errorlevel 1 goto :error
    "%TEMP%\python-3.12.10-amd64.exe" /quiet InstallAllUsers=0 Include_launcher=1 Include_pip=1 Include_test=0 PrependPath=0 Shortcuts=0
    if errorlevel 1 goto :error
    del "%TEMP%\python-3.12.10-amd64.exe" >nul 2>&1
    if exist "%LocalAppData%\Programs\Python\Python312\python.exe" set "PY312=%LocalAppData%\Programs\Python\Python312\python.exe"
)

if not defined PY312 (
    echo ERROR: Python 3.12 could not be located after setup.
    goto :error
)

"%PY312%" -c "import sys; assert sys.version_info[:2] == (3,12), sys.version" || goto :error

echo Using: %PY312%
echo.

REM Build in an isolated environment so Python 3.13 or other installed
REM packages cannot interfere with this release.
if exist ".pose_build_venv" rmdir /s /q ".pose_build_venv"
"%PY312%" -m venv ".pose_build_venv" || goto :error
set "BUILDPY=%CD%\.pose_build_venv\Scripts\python.exe"

"%BUILDPY%" -m pip install --upgrade pip setuptools wheel || goto :error
"%BUILDPY%" -m pip install "pyinstaller>=6.10,<7" "mediapipe==0.10.21" "pillow>=10" "numpy<2" "tkinterdnd2>=0.6,<1" || goto :error
REM Optional: RTMPose joint refinement. A failure here must not stop the build.
"%BUILDPY%" -m pip install rtmlib onnxruntime || echo WARNING: RTMPose not installed - the EXE will use MediaPipe only.

REM Bundle the MediaPipe Tasks fallback model so the final EXE does not need
REM an internet connection when Photo to Pose is used.
if not exist "pose_landmarker_full.task" (
    echo Downloading the Photo to Pose model for bundling...
    powershell -NoProfile -ExecutionPolicy Bypass -Command "$ErrorActionPreference='Stop'; Invoke-WebRequest -Uri 'https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_full/float16/1/pose_landmarker_full.task' -OutFile '%CD%\pose_landmarker_full.task'"
    if errorlevel 1 goto :error
)

echo.
echo Building Pose Animator.exe with MediaPipe + model included...
"%BUILDPY%" -m PyInstaller --noconfirm --clean "Pose_Animator.spec" || goto :error

if not exist "dist\Pose Animator.exe" (
    echo ERROR: PyInstaller finished but dist\Pose Animator.exe was not found.
    goto :error
)

echo.
echo ============================================================
echo SUCCESS: dist\Pose Animator.exe
echo.
echo Photo to Pose dependencies and the pose model are bundled.
echo The receiving PC does NOT need Python, pip, CMD, MediaPipe,
echo or a separate model download.
echo ============================================================
pause
exit /b 0

:error
echo.
echo ============================================================
echo BUILD FAILED.
echo The builder did not modify your working Pose Animator source.
echo Check the error shown above.
echo ============================================================
pause
exit /b 1
