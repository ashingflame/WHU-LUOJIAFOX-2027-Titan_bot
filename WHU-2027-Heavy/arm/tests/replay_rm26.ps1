$ErrorActionPreference='Stop'
$oldPath=$env:Path
Push-Location (Join-Path $PSScriptRoot '..')
try {
New-Item -ItemType Directory -Force -Path build | Out-Null
if (-not (Get-Command g++ -ErrorAction SilentlyContinue)) {
$env:Path="D:\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin;"+$env:Path
}
$lf='../chassis/RM2027-LFCore'
$c="$lf/4_Application/Chassis"
$m="$lf/1_Middleware"
$extra=@(Get-ChildItem -LiteralPath "$m/Algorithm" -Directory|ForEach-Object {"-I"+$_.FullName})
g++ @extra -std=c++14 -Wall -Wextra -Werror -O2 -DWHEEL_CAN=1 -DYAW_CAN=3 -I../chassis/tests/stubs -I../shared -IRM2027-LFCore/4_Application/Arm "-I$c" "-I$lf/3_LuojiaFox" "-I$m/Algorithm/CRC" "-I$m/Algorithm/PID" "-I$m/Driver/CAN" "-I$lf/2_Device/Motor" tests/replay_rm26.cpp "$c/vt13.cpp" "$c/arm_forward.cpp" "$m/Algorithm/CRC/CRC8_CRC16.c" -o build/replay_rm26.exe
if ($LASTEXITCODE -ne 0) { throw "replay build failed" }
python -B replay_rm26.py
if ($LASTEXITCODE -ne 0) { throw "offline check failed" }
} finally {
    $env:Path=$oldPath
    Pop-Location
}
