@echo off
start "Planner Web Viewer" /min wsl.exe -d Ubuntu-22.04 -- bash /mnt/d/autoware_planning_simulation/plannner_webviewer/start.sh
timeout /t 3 /nobreak >nul
start "" http://127.0.0.1:8765
