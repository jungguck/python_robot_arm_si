@echo off
rem TX-EDGE-009 web (record_app :8420) -> this laptop :8430, also open to same Wi-Fi (phone: http://<laptop Wi-Fi IP>:8430)
rem Reconnects by itself when the PT-NHS relay drops. Close this window to stop.
rem   PC browser: http://127.0.0.1:8430
rem   (Keep this file ASCII-only: Korean text breaks cmd.exe parsing.)
:loop
echo [%date% %time%] connecting tunnel to tx-edge-009 ...
ssh -N -g -o BatchMode=yes -o ServerAliveInterval=15 -o ServerAliveCountMax=4 -o ExitOnForwardFailure=yes -L 0.0.0.0:8430:127.0.0.1:8420 tx-edge-009
echo [%date% %time%] tunnel dropped - retry in 5s (close window to stop)
timeout /t 5 /nobreak >nul
goto loop
