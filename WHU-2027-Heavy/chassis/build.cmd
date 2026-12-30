@echo off
setlocal
pushd "%~dp0" || exit /b 1
if exist "C:\msys64\ucrt64\bin\arm-none-eabi-gcc.exe" set "PATH=C:\msys64\ucrt64\bin;C:\msys64\usr\bin;%PATH%"
set "mode=default"
set "run_test=0"
if /i "%~1"=="monitor" set "mode=monitor"
if /i "%~1"=="default" set "mode=default"
if /i "%~2"=="test" set "run_test=1"
if /i "%~1"=="test" set "run_test=1"
if /i "%~1"=="monitor" if not "%~2"=="" if /i not "%~2"=="test" goto usage
if /i "%~1"=="default" if not "%~2"=="" if /i not "%~2"=="test" goto usage
set "monitor_flag=0"
set "dir=default"
set "target=WHU_2027_Heavy_Chassis_Default"
if "%mode%"=="monitor" (
    set "monitor_flag=1"
    set "dir=can2_monitor"
    set "target=WHU_2027_Heavy_Chassis_CAN2_Monitor"
)
echo Build %mode% (CAN2_MONITOR_ONLY=%monitor_flag%)
if "%run_test%"=="1" (
    make test CAN2_MONITOR_ONLY=%monitor_flag%
    if errorlevel 1 goto failed
)
make board-chassis -j8 CAN2_MONITOR_ONLY=%monitor_flag%
if errorlevel 1 goto failed
echo Firmware: build\%dir%\%target%.bin
popd
exit /b 0
:usage
echo Usage: build.cmd [default^|monitor] [test]
:failed
popd
exit /b 1
