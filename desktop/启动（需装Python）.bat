@echo off
chcp 65001 >nul
cd /d "%~dp0"
title MoInk 桌面端

rem ---------------------------------------------------------------
rem 找一个可用的 Python。Windows 自带的 python.exe 常常只是应用商店
rem 的占位符，直接跑会弹商店；所以先试 py 启动器，再试 python，
rem 并且真的执行一次才算数（-c 能过才认）。
rem ---------------------------------------------------------------
set "PYEXE="

py -3 -c "import sys" >nul 2>&1
if not errorlevel 1 set "PYEXE=py -3"

if not defined PYEXE (
    python -c "import sys" >nul 2>&1
    if not errorlevel 1 set "PYEXE=python"
)

if not defined PYEXE (
    if exist "%LOCALAPPDATA%\Programs\Python\Python313\python.exe" set "PYEXE=%LOCALAPPDATA%\Programs\Python\Python313\python.exe"
)
if not defined PYEXE (
    if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" set "PYEXE=%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
)
if not defined PYEXE (
    if exist "C:\Python313\python.exe" set "PYEXE=C:\Python313\python.exe"
)
if not defined PYEXE (
    if exist "C:\Python312\python.exe" set "PYEXE=C:\Python312\python.exe"
)

if not defined PYEXE (
    echo.
    echo   [X] 没有找到 Python
    echo.
    echo   请先安装 Python 3.10 或更高版本：
    echo     https://www.python.org/downloads/
    echo.
    echo   安装时务必勾选 "Add python.exe to PATH"
    echo.
    pause
    exit /b 1
)

echo   使用解释器: %PYEXE%

rem ---------------------------------------------------------------
rem 检查依赖，缺了就装。四个包缺一个都会导致界面起不来。
rem ---------------------------------------------------------------
%PYEXE% -c "import numpy, PIL, serial, PySide6" >nul 2>&1
if errorlevel 1 (
    echo.
    echo   首次运行，正在安装依赖，约 100 MB，请耐心等...
    echo.
    %PYEXE% -m pip install -r requirements.txt
    if errorlevel 1 (
        echo.
        echo   [X] 依赖安装失败，请检查网络后重试。
        echo       也可以手动执行:  %PYEXE% -m pip install -r requirements.txt
        echo.
        pause
        exit /b 1
    )
)

echo   启动中...
%PYEXE% app.py

if errorlevel 1 (
    echo.
    echo   程序异常退出。把上面的报错信息截图发出来。
    echo.
    pause
)
