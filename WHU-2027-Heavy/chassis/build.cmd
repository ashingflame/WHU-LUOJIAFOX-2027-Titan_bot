@echo off
setlocal
pushd "%~dp0" || exit /b 1
if exist "C:\msys64\ucrt64\bin\arm-none-eabi-gcc.exe" set "PATH=C:\msys64\ucrt64\bin;C:\msys64\usr\bin;%PATH%"
set "bus=%~1"
if "%bus%"=="" set "bus=1"
if not "%bus%"=="1" if not "%bus%"=="2" if not "%bus%"=="3" goto usage
set "defaultYaw=2"
if "%bus%"=="2" set "defaultYaw=3"
set "yaw=%~3"
if "%yaw%"=="" set "yaw=%defaultYaw%"
if not "%yaw%"=="2" if not "%yaw%"=="3" goto usage
if "%yaw%"=="%bus%" goto usage
echo Wheel CAN%bus%, yaw CAN%yaw%
if /i "%~2"=="test" (
    make test WHEEL_CAN=%bus% YAW_CAN=%yaw%
    if errorlevel 1 goto failed
)
make board-chassis -j8 WHEEL_CAN=%bus% YAW_CAN=%yaw%
if errorlevel 1 goto failed
if "%yaw%"=="%defaultYaw%" (
    echo Firmware: build\can%bus%\WHU_2027_Heavy_Chassis_CAN%bus%.bin
) else (
    echo Firmware: build\can%bus%-yaw%yaw%\WHU_2027_Heavy_Chassis_CAN%bus%_YAW%yaw%.bin
)
popd
exit /b 0
:usage
echo Usage: build.cmd [wheel 1^|2^|3] [test^|build] [yaw 2^|3, separate from wheels]
:failed
popd
exit /b 1
