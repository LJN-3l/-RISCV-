@echo off
setlocal
set PYTHONUTF8=1
"%~dp0..\fixed-stops-20261115\duoia-mapping\runtime\python.exe" -X utf8 "%~dp0..\website-bridge-20261118\launcher.py" --local --tuning
if errorlevel 1 pause
