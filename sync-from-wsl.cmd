@echo off
wsl.exe -d Ubuntu-24.04 --cd /home/setsuna/nav-car-sim -- python3 scripts/sync_windows_workspace.py
exit /b %errorlevel%
