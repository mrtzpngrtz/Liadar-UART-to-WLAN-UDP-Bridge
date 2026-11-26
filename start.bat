@echo off
rem LiDAR-Wand starten (Doppelklick).
rem Beim ersten Start wird einmalig eine eigene Python-Umgebung (pc\.venv) mit den
rem noetigen Paketen angelegt. Danach startet das Programm sofort.
setlocal
cd /d "%~dp0pc"
if not exist ".venv\Scripts\python.exe" (
    echo Erster Start: Python-Umgebung wird eingerichtet, bitte kurz warten ...
    python -m venv .venv
    ".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -q -r requirements.txt
)
".venv\Scripts\python.exe" -c "import pygame, numpy" 2>nul
if errorlevel 1 (
    echo.
    echo Die Python-Umgebung ist unvollstaendig.
    echo Ordner "pc\.venv" loeschen und start.bat erneut ausfuehren.
    echo Voraussetzung: Python 3.10 oder neuer von python.org, bei der Installation "Add to PATH" anhaken.
    pause
    exit /b 1
)
".venv\Scripts\python.exe" lidar_wall.py %*
if errorlevel 1 pause
