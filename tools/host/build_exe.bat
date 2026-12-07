@echo off
setlocal
cd /d "%~dp0"
call start.bat --install-only
if errorlevel 1 exit /b 1
".venv\Scripts\python.exe" -m pip install "pyinstaller>=6,<7"
if errorlevel 1 exit /b 1
".venv\Scripts\python.exe" -m PyInstaller --noconfirm --clean --windowed --onefile --name MECH368 --exclude-module PyQt5 --exclude-module PyQt6 --exclude-module matplotlib --exclude-module scipy main.py
exit /b %errorlevel%
