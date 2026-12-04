@echo off
chcp 65001 >nul
cd /d %~dp0..
call .\settings.bat
if not exist from_pi mkdir from_pi
echo 파이 기록 가져오기 - 파이 비밀번호를 입력하세요
scp -r %PI_USER%@%PI%:maze_home/logs %PI_USER%@%PI%:maze_home/vla_data from_pi\
.venv\Scripts\python pc\run_report.py "from_pi\logs\station_test_2*.jsonl" --name 정하기테스트 --out test_decide\reports
echo 표: test_decide\reports  (decision_sheet.csv 와 같이 보기)
pause
