@echo off
setlocal
cd /d "%~dp0"
set PYTHONUTF8=1
"%~dp0outputs\fixed-stops-20261115\duoia-mapping\runtime\python.exe" -X utf8 "%~dp0check_planning.py"
if errorlevel 1 pause