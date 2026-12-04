@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
rem 1안 부품 테스트: 판을 눌러 키가 한 번씩 찍히는지 (로봇 꺼도 됨). q = 끝
.venv\Scripts\python pc\pc_station.py --robot %PI% --order 기린,강아지,코끼리 %KEYS%
pause
