@echo off
rem The force curves of the machine on a web page (chart_web.py). Double-click, or chart_web.bat --port COM6
cd /d "%~dp0"
python -c "import serial" 2>nul
if not errorlevel 1 (
    python chart_web.py %*
) else if exist "D:\esp\tools61\python_env\idf6.1_py3.12_env\Scripts\python.exe" (
    rem pyserial is in the Python of ESP-IDF on this PC
    "D:\esp\tools61\python_env\idf6.1_py3.12_env\Scripts\python.exe" chart_web.py %*
) else (
    echo pyserial is missing: pip install pyserial
)
pause
