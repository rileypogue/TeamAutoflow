@echo off
rem Flowbench launcher for Windows. Put this file in the TeamAutoflow folder (next to pyproject.toml),
rem then double-click it, or make a desktop shortcut to it.

title Flowbench

rem Run from the scripts folder no matter where this file is launched from: the GUI saves runs to
rem ..\data relative to where it is started, and imports DAQ.py, map_sensor.py, ... from there.
cd /d "%~dp0scripts"
if errorlevel 1 (
    echo Could not find the scripts folder next to this file: "%~dp0scripts"
    pause
    exit /b 1
)

rem Find uv: on PATH, or in the default install location
set "UV=uv"
where uv >nul 2>nul
if errorlevel 1 set "UV=%USERPROFILE%\.local\bin\uv.exe"
if not exist "%UV%" if not "%UV%"=="uv" (
    echo uv was not found. Install it from https://docs.astral.sh/uv/ and try again.
    pause
    exit /b 1
)

echo Starting Flowbench GUI...
rem uv run uses the project's locked environment (installs or updates it first if needed)
"%UV%" run python main_gui.py
if errorlevel 1 (
    echo.
    echo The GUI exited with an error. Read the messages above.
    pause
)
