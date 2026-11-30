@echo off
cd /d "%~dp0debugger"
uv run python server.py --open
if errorlevel 1 pause
