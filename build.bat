@echo off
chcp 65001 > nul
setlocal
cd /d "%~dp0"

set "PATH=D:\Support Library\MinGW\MinGW\ucrt64\bin;C:\Program Files\Microsoft Visual Studio\2022\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin;%PATH%"

if /i "%~1"=="clean" (
    if exist build rmdir /s /q build
)

if not exist "build\CMakeCache.txt" (
    cmake -B build -G "MinGW Makefiles" -DCMAKE_C_COMPILER="D:/Support Library/MinGW/MinGW/ucrt64/bin/gcc.exe" -DCMAKE_BUILD_TYPE=Release
)

cmake --build build --parallel
if errorlevel 1 (
    pause
    exit /b 1
)

echo.
echo [完成] 头文件与库已打包至: %~dp0build\dist\
echo ========================================================
if exist "build\dist\bin\phys_test.exe" (
    "build\dist\bin\phys_test.exe"
)
echo ========================================================
pause

