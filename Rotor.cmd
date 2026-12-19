@echo off
setlocal
cd /d "%~dp0"
call run.cmd rotor play
if errorlevel 1 pause
