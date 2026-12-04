@echo off
chcp 65001 >nul
cd /d %~dp0
call .\settings.bat
echo 파이(%PI%)에 코드 올리기 - 파이 비밀번호를 입력하세요
scp pi\*.py pi\*.json %PI_USER%@%PI%:maze_home/
echo 끝 (오류가 없으면 성공)
pause
