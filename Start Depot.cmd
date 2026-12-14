@echo off
cd /d "%~dp0"
wsl.exe -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash && python3 run.py --rviz"
if errorlevel 1 pause
