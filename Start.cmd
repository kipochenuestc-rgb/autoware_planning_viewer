@echo off
start "Planner Web Viewer" /min wsl.exe -d Ubuntu-22.04 -- bash /mnt/e/autoware_planning_simulation/start.sh
timeout /t 3 /nobreak >nul
start "" http://127.0.0.1:8765
