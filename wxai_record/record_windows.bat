@echo off
rem WXAI wrist camera recording + arm jog. Double-click: web UI starts and browser opens.
rem   Closing this window stops the UI (stop recording in the UI first).
rem   Arm server (robot\arm_server.py) runs inside WSL Ubuntu in its own window (arm driver is Linux-only).
rem   Saved to: Desktop\jetson_episodes\record\<start time>\
rem   Use from phone (laptop hotspot, no site Wi-Fi): record_windows.bat phone
rem   (Keep this file ASCII-only: Korean text breaks cmd.exe parsing.)
cd /d "%~dp0"
set "WEB_HOST=127.0.0.1"
if /i "%~1"=="phone" (
  rem Phone mode: web also reachable from phone on laptop hotspot / same network (no login - trusted network only)
  set "WEB_HOST=0.0.0.0"
  echo [phone] Turn on Windows Mobile Hotspot, connect phone to it, then open on phone:
  echo [phone]   http://192.168.137.1:8420   (hotspot address; other laptop IPs listed below)
  for /f "tokens=2 delims=:" %%a in ('ipconfig ^| findstr /c:"IPv4"') do for /f "tokens=*" %%b in ("%%a") do echo [phone]   http://%%b:8420
)
where wsl >nul 2>nul
if errorlevel 1 (
  echo [info] WSL not found: arm control off, recording still works. See README WSL setup.
  goto app
)
start "WXAI arm server (WSL)" wsl -d Ubuntu -u root -e /bin/bash -c "/opt/wxai/bin/python robot/arm_server.py || read -p 'arm server error - did you run setup_wsl_arm.bat? Press Enter to close'"
:app
start "" /b cmd /c "timeout /t 2 /nobreak >nul & start "" http://127.0.0.1:8420/"
python backend\record_app.py --host %WEB_HOST%
pause
