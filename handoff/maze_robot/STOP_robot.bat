@echo off
chcp 65001 >nul
cd /d %~dp0
call .\settings.bat
ssh %PI_USER%@%PI% "python3 ~/stop.py; pkill -f 'mission[.]py'"
pause
