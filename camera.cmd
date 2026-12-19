@echo off
call "%~dp0run.cmd" camera 0 both --record
if errorlevel 1 pause
