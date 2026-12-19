@echo off
setlocal
cd /d "%~dp0"
if not defined OpenCV_DIR set "OpenCV_DIR=C:\opencv\opencv\build\x64\vc16\lib"
set "PATH=%OpenCV_DIR%\..\bin;%PATH%"
if not exist build\dawn.exe call build.cmd
if not exist build\dawn.exe exit /b 1
if "%~1"=="" (build\dawn.exe demo) else (build\dawn.exe %*)
