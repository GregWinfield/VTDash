@echo off
rem One-time setup on a new machine: checks Python, installs pyserial, tests.
cd /d "%~dp0"

python --version >nul 2>&1
if errorlevel 1 goto nopython
python -c "import sys; sys.exit(0 if sys.version_info >= (3, 9) else 1)"
if errorlevel 1 goto oldpython

echo Installing pyserial...
python -m pip install --upgrade pyserial
if errorlevel 1 goto pipfailed

echo.
echo Checking it all works...
python -m unittest discover -s tests
echo.
echo Serial ports on this machine (plug the ALDL cable in to see it here):
python vtdash.py --list-ports
echo.
echo Done. Try run_sim.bat now, and use run_dash.bat in the car.
pause
exit /b 0

:nopython
echo Python isn't installed on this machine.
echo Install it from https://www.python.org/downloads/ and tick "Add python.exe to PATH",
echo or open a terminal and run:  winget install Python.Python.3.13
echo Then run setup.bat again.
pause
exit /b 1

:oldpython
python --version
echo VTDash needs Python 3.9 or newer. Install a newer one from https://www.python.org/downloads/
pause
exit /b 1

:pipfailed
echo Installing pyserial failed. This step needs the internet once; try again when connected.
pause
exit /b 1
