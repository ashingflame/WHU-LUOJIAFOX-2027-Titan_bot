@echo off
setlocal
pushd "%~dp0" || exit /b 1
if exist "C:\msys64\ucrt64\bin\arm-none-eabi-gcc.exe" set "PATH=C:\msys64\ucrt64\bin;C:\msys64\usr\bin;%PATH%"
set "bus=%~1"
if "%bus%"=="" set "bus=1"
if not "%bus%"=="1" if not "%bus%"=="2" if not "%bus%"=="3" goto usage
if /i "%~2"=="test" (
    make test WHEEL_CAN=%bus%
    if errorlevel 1 goto failed
)
make board-chassis -j8 WHEEL_CAN=%bus%
if errorlevel 1 goto failed
echo Firmware: build\can%bus%\WHU_2027_Heavy_Chassis_CAN%bus%.bin
popd
exit /b 0
:usage
echo Usage: build.cmd [1^|2^|3] [test]
:failed
popd
exit /b 1
