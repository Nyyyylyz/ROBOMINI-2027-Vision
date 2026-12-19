@echo off
setlocal
cd /d "%~dp0"
if not exist "build\dawn_field.exe" (
  if not exist "build.cmd" goto missing
  call build.cmd
  if errorlevel 1 goto fail
)
if not defined OpenCV_DIR set "OpenCV_DIR=C:\opencv\opencv\build\x64\vc16\lib"
if not exist "build\opencv_world4140.dll" set "PATH=%OpenCV_DIR%\..\bin;%PATH%"
if exist "runtime\python.exe" set "DAWN_PYTHON=%CD%\runtime\python.exe"
if defined DAWN_PYTHON goto launch
where py.exe >nul 2>nul
if not errorlevel 1 (
  py -3 -B field\match.py %*
  goto result
)
set "DAWN_PYTHON=python.exe"
:launch
"%DAWN_PYTHON%" -B field\match.py %*
:result
if not errorlevel 1 exit /b 0
set "rc=%errorlevel%"
if not "%~1"=="" exit /b %rc%
echo Could not run the simulation. Use the complete Win64 folder or set DAWN_PYTHON.
pause
exit /b %rc%
:missing
echo Missing build\dawn_field.exe. Extract the entire archive before launching.
:fail
if "%~1"=="" pause
exit /b 1
