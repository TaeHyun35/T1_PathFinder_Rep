@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
rem 2안 부품 테스트: 출구 카메라가 손가락 숫자를 읽는지 (로봇 없이). q = 끝
.venv\Scripts\python pc\exit_station.py --src %CAM% --test
pause
