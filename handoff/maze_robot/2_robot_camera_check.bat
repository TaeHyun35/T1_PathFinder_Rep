@echo off
chcp 65001 >nul
cd /d %~dp0
call .\settings.bat
echo 로봇 카메라 확인 (1안 녹화 = 로봇 카메라로 카드 밀기 장면 저장)
ssh %PI_USER%@%PI% "cd ~/maze_home && python3 cam_check.py"
if not exist from_pi mkdir from_pi
scp %PI_USER%@%PI%:maze_home/logs/cam_check.jpg from_pi\cam_check.jpg && start "" from_pi\cam_check.jpg
pause
