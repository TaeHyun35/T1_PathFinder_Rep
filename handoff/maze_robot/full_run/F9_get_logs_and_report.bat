@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
if not exist from_pi mkdir from_pi
echo 파이 기록 가져오기 - 파이 비밀번호를 입력하세요
scp -r %PI_USER%@%PI%:maze_home/logs %PI_USER%@%PI%:maze_home/vla_data from_pi\
.venv\Scripts\python pc\run_report.py "from_pi\logs\station_final_2*.jsonl" --name 시나리오전체 --out full_run\reports
echo 표: full_run\reports   녹화(1안): from_pi\vla_data
pause
