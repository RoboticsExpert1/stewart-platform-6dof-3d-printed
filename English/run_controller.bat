@echo off
cd /d "%~dp0"
python controller\app.py %*
pause
