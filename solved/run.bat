@echo off
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo Run setup.bat first.
    pause
    exit /b 1
)
if "%~1"=="" (
    ".venv\Scripts\python.exe" -m burgerlab.run_all
) else (
    ".venv\Scripts\python.exe" %*
)
set "result=%errorlevel%"
pause
exit /b %result%
