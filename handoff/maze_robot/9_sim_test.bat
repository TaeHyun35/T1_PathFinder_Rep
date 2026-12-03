@echo off
chcp 65001 >nul
cd /d %~dp0
rem 로봇 없이: 우리 미로 시뮬에서 1안 한 판 (그림은 pi\logs 에)
.venv\Scripts\python pi\mission.py run --sim --known --maze real --stage keys --seed 1 --no-record
pause
