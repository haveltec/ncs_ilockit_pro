@echo off
cd /d "%~dp0"
python program_device.py --update %*
pause
