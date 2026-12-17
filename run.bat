@echo off
rem Windows equivalent of run.sh. First time:
rem   py -3 -m venv .venv ^&^& .venv\Scripts\pip install -r requirements.txt
cd /d "%~dp0"
".venv\Scripts\python.exe" vive_cam.py --imu --preview %*
