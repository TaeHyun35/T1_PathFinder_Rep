@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
rem 마이크로 순서 말하기. 마이크가 안 되면: T3_plan1_pc.bat 기린,강아지,코끼리
if "%1"=="" (.venv\Scripts\python pc\pc_station.py --robot %PI% --voice %KEYS% %DOOR%) else (.venv\Scripts\python pc\pc_station.py --robot %PI% --order %1 %KEYS% %DOOR%)
pause
