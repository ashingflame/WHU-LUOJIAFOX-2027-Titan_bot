@echo off
setlocal
pushd "%~dp0" || exit /b 1
start "MC02 UART7" pythonw.exe -B watch.py
popd
