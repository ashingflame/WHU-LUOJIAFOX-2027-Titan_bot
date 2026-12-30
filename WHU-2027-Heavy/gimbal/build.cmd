@echo off
setlocal
pushd "%~dp0" || exit /b 1
if exist "C:\msys64\ucrt64\bin\arm-none-eabi-gcc.exe" set "PATH=C:\msys64\ucrt64\bin;C:\msys64\usr\bin;%PATH%"
if /i "%~1"=="test" (
    make test
    if errorlevel 1 goto failed
)
make board-gimbal -j8
if errorlevel 1 goto failed
echo Firmware: build\board_gimbal\WHU_2027_Heavy_Gimbal.bin
popd
exit /b 0
:failed
popd
exit /b 1
