@echo off
chcp 65001 >nul
cd /d %~dp0
echo 로봇 목소리(SunHi 밝게) 미션 대사를 미리 만들기 (인터넷 필요, 1~3분). 한 번만 하면 됩니다.
.venv\Scripts\python -m pip install -q edge-tts
.venv\Scripts\python pc\voice.py
echo 들어 보기: .venv\Scripts\python pc\voice.py 기린을 발견했습니다, 숫자는 4입니다
pause
