@echo off
rem Arm control setup (once, after reboot). Double-click.
rem   Installs WSL Ubuntu if missing, then the arm driver (trossen_arm) into /opt/wxai inside Ubuntu (as root).
rem   (Keep this file ASCII-only: Korean text breaks cmd.exe parsing.)
set WSL_UTF8=1
cd /d "%~dp0"
wsl -l -q 2>nul | findstr /i ubuntu >nul
if not errorlevel 1 goto have_ubuntu
echo [0/2] Installing Ubuntu...
wsl --install -d Ubuntu --no-launch
wsl -l -q 2>nul | findstr /i ubuntu >nul
if not errorlevel 1 goto have_ubuntu
echo [ERROR] Ubuntu still missing. Did you reboot? If yes, send the messages above.
pause
exit /b 1
:have_ubuntu
echo [1/2] Installing python3-venv...
wsl -d Ubuntu -u root -e bash -c "apt-get update && apt-get install -y python3-venv python3-pip"
if errorlevel 1 goto fail
echo [2/2] Creating /opt/wxai venv + installing trossen_arm...
wsl -d Ubuntu -u root -e bash -c "python3 -m venv /opt/wxai && /opt/wxai/bin/pip install -U pip trossen_arm && /opt/wxai/bin/python -c 'import trossen_arm' && echo trossen_arm OK"
if errorlevel 1 goto fail
echo.
echo DONE. Now record_windows.bat also opens the arm server window.
pause
exit /b 0
:fail
echo [ERROR] See the messages above.
pause
exit /b 1
