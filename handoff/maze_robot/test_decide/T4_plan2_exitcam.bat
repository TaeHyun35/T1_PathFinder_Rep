@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
.venv\Scripts\python pc\exit_station.py --robot %PI% --src %CAM% --save data\exit_cam %DOOR%
pause
