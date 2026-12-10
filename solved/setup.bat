@echo off
cd /d "%~dp0"
py -3.12 -m venv .venv || goto :error
".venv\Scripts\python.exe" -m pip install --upgrade "pip>=25.1" || goto :error
".venv\Scripts\python.exe" -m pip install --group lab || goto :error
echo Setup complete. Run run.bat.
pause
exit /b 0

:error
echo Setup failed. Check that Python 3.12 and Internet access are available.
pause
exit /b 1
