@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
if "%1"=="" (.venv\Scripts\python pc\pc_station.py --robot %PI% --voice) else (.venv\Scripts\python pc\pc_station.py --robot %PI% --order %1)
pause
