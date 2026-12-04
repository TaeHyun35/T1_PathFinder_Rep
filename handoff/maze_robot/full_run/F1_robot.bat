@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
echo [시나리오 전체] 방식 %PLAN% (keys=1안, gesture=2안). 멈추기: Ctrl+C 또는 STOP_robot.bat
if "%PLAN%"=="keys" echo 1안: 카드 밀기 장면을 로봇 카메라로 자동 녹화 (파이 ~/maze_home/vla_data)
ssh -t %PI_USER%@%PI% "cd ~/maze_home && ~/handenv/bin/python mission.py run --station --known --stage %PLAN% --log-tag final"
pause
