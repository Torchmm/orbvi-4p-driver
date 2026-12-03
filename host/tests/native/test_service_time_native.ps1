$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$build = Join-Path $root 'build-native-time'
New-Item -ItemType Directory -Force $build | Out-Null
$source = Get-Content -Raw "$root/board/src/service_main.cpp"
$begin = $source.IndexOf('struct Options {')
$end = $source.IndexOf('std::array<std::uint8_t, 16> random_id()')
$prefix = @'
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <cerrno>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
using Clock = std::chrono::steady_clock;
'@
Set-Content "$build/service-options.cpp" ($prefix + "`n" + $source.Substring($begin, $end-$begin) + (Get-Content -Raw "$root/board/tests/test_service_time_options.cpp"))
$commands = @"
@echo off
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /W4 /utf-8 "$build/service-options.cpp" /Fo"$build/service-options.obj" /Fe"$build/test-service-options.exe"
if errorlevel 1 exit /b 1
"$build/test-service-options.exe"
exit /b %errorlevel%
"@
Set-Content "$build/service-options.cmd" $commands
& cmd /c "$build/service-options.cmd"
if ($LASTEXITCODE -ne 0) { throw "Service native test failed ($LASTEXITCODE)" }
