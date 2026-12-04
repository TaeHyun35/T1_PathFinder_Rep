@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
echo [테스트] 2안 로봇 시작 (멈추기: Ctrl+C 또는 STOP_robot.bat)
ssh -t %PI_USER%@%PI% "cd ~/maze_home && ~/handenv/bin/python mission.py run --station --known --stage gesture --log-tag test"
pause
