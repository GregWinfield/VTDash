@echo off
rem Live dash + log from the car. Start the engine first.
cd /d "%~dp0"
python vtdash.py %*
pause
