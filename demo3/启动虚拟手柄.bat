@echo off
chcp 65001 >nul
cd /d "%~dp0"
C:\Python313\python.exe host\ble_gamepad_bridge.py --mode ble --port COM11
pause
