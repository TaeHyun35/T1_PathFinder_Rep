@echo off
chcp 65001 >nul
cd /d %~dp0
call .\settings.bat
echo 수동 촬영 조종 (움직이기 + 손 주먹/검지 + 말하기). 파이 비밀번호를 물으면 입력하세요.
scp pi\web_manual.py %PI_USER%@%PI%:maze_home/
scp -r pc\models\voice_sunhi_bright\. %PI_USER%@%PI%:maze_home/voice/
start "" cmd /c "timeout /t 8 >nul & start http://%PI%:8080"
echo 브라우저에서 http://%PI%:8080 이 열립니다. 끝: 이 창에서 Ctrl+C. 위험하면 STOP_robot.bat
ssh -t %PI_USER%@%PI% "cd ~/maze_home && ~/handenv/bin/python web_manual.py"
pause
