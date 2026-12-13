@echo off
setlocal
set PYTHONUTF8=1
"%~dp0runtime\python.exe" -X utf8 "%~dp0..\..\website-bridge-20261118\launcher.py" --local
if errorlevel 1 pause
