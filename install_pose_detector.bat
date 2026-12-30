@echo off
title Repair Photo Pose Detector
py -3 -m pip install --upgrade pillow numpy mediapipe "tkinterdnd2>=0.6,<1"
if errorlevel 1 goto failed
if not exist "%~dp0pose_landmarker_full.task" powershell -NoProfile -ExecutionPolicy Bypass -Command "Invoke-WebRequest -Uri 'https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_full/float16/1/pose_landmarker_full.task' -OutFile '%~dp0pose_landmarker_full.task'"
if errorlevel 1 goto failed
REM Optional RTMPose refinement (more accurate joint positions). Failure is not fatal.
py -3 -m pip install rtmlib onnxruntime
if errorlevel 1 echo Optional RTMPose install failed - Photo to Pose will use MediaPipe only.
echo.
echo Repair/setup finished. Reopen Photo to Pose to use the detector.
pause
exit /b 0
:failed
echo.
echo Installation failed. Check the message above, then run this file again.
pause
exit /b 1
