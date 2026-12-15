@echo off
rem The dash fed by a simulated car, no cable needed.
cd /d "%~dp0"
python vtdash.py --sim %*
pause
