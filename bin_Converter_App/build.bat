@echo off
REM Build canlog2csv.exe with MinGW (gcc must be on PATH, or set MINGW_BIN).
REM Example with a local MinGW that is not on PATH:
REM   set MINGW_BIN=D:\dev\mingw\bin\gcc.exe
setlocal
if "%MINGW_BIN%"=="" set MINGW_BIN=gcc
"%MINGW_BIN%" -O3 -march=native -mtune=native -Wall -Wextra -std=gnu11 -s -o canlog2csv.exe canlog2csv.c
if errorlevel 1 (
    echo Build failed.
    exit /b 1
)
echo Built canlog2csv.exe
endlocal
