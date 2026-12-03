@echo off
setlocal
set "chassis_python=%LOCALAPPDATA%\STM32-Chassis-Control\Scripts\python.exe"
if not exist "%chassis_python%" set "chassis_python=python.exe"
"%chassis_python%" "%~dp0chassis_control.py"
if errorlevel 1 pause
