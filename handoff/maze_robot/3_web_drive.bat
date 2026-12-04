@echo off
chcp 65001 >nul
cd /d %~dp0
call .\settings.bat
echo 웹 수동 운전 (균형추 무게 테스트 + 스피커 말하기). 파이 비밀번호를 물으면 입력하세요.
scp pi\web_drive.py %PI_USER%@%PI%:maze_home/
start "" cmd /c "timeout /t 5 >nul & start http://%PI%:8080"
echo 브라우저에서 http://%PI%:8080 이 열립니다. 끝낼 때 이 창에서 Ctrl+C. 위험하면 STOP_robot.bat
ssh -t %PI_USER%@%PI% "cd ~/maze_home && python3 web_drive.py"
pause
