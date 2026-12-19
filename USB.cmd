@echo off
setlocal
cd /d "%~dp0"
chcp 65001 >nul
call run.cmd usb
if errorlevel 1 pause
