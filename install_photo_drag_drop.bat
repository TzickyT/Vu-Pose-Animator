@echo off
py -3 -m pip install "tkinterdnd2>=0.6,<1"
if errorlevel 1 goto failed
echo Restart Pose Animator to enable photo file drops.
pause
exit /b 0
:failed
echo Installation failed. Upload buttons still work without drag-and-drop.
pause
exit /b 1
