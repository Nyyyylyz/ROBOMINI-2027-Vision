@echo off
setlocal
set VSLANG=1033
cd /d "%~dp0"
if not defined OpenCV_DIR set "OpenCV_DIR=C:\opencv\opencv\build\x64\vc16\lib"
if not defined VSINSTALLDIR call "%ProgramFiles%\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
if errorlevel 1 exit /b 1
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release "-DOpenCV_DIR=%OpenCV_DIR%"
if errorlevel 1 exit /b 1
cmake --build build
if errorlevel 1 exit /b 1
set "PATH=%OpenCV_DIR%\..\bin;%PATH%"
ctest --test-dir build --output-on-failure
