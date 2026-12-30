@echo off
cd /d "%~dp0"

start "" cmd /k "python receive.py"
start "" cmd /k "python monitor.py"
start "" cmd /k "python transmit.py"

exit