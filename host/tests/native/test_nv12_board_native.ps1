param([string]$VsEnvironment = 'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$build = Join-Path $root 'build-native-nv12/board-stubs'
$compat = Join-Path $build 'compat-types'
New-Item -ItemType Directory -Force "$compat/sys" | Out-Null
# These definitions only make the BSP stub test portable. They are never used
# to build production binaries or to claim Linux ABI compatibility.
Set-Content "$compat/unistd.h" '#pragma once'
Set-Content "$compat/sys/time.h" @'
#pragma once
struct timeval { long long tv_sec; long long tv_usec; };
typedef long long suseconds_t;
'@
Set-Content "$compat/fcntl.h" @'
#pragma once
#define F_GETFD 1
inline int fcntl(int, int) { return -1; }
'@
# Test the actual production option parser without linking Linux runtime code.
$source = Get-Content -Raw "$root/board/src/main.cpp"
$tests = Get-Content -Raw "$root/board/tests/test_main_options.cpp"
$parser = $source.Substring(0, $source.IndexOf('void require_audited_rggb_tuning'))
$testBody = $tests.Substring($tests.IndexOf('#include <cassert>'))
Set-Content "$build/test-main-options.cpp" ($parser + "`n} // namespace`n" + $testBody)
$commands = @"
@echo off
call "$VsEnvironment" >nul
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /utf-8 /I"$compat" /Iprotocol/include /Ihost/include /Iboard/include /Iboard/vendor/x5/include board/src/x5_camera_group.cpp board/src/nv12_transform.cpp board/tests/test_x5_camera_group_stub.cpp /Fobuild-native-nv12/board-stubs/ /Fe"$build/test-board.exe"
if errorlevel 1 exit /b 1
"$build/test-board.exe"
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /utf-8 /Gy /I"$compat" /Ihost/tests/native_compat /Iprotocol/include /Ihost/include /Iboard/include /Iboard/vendor/x5/include "$build/test-main-options.cpp" /Fobuild-native-nv12/board-stubs/ /Fe"$build/test-main-options.exe" /link /OPT:REF
if errorlevel 1 exit /b 1
"$build/test-main-options.exe"
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /utf-8 /Ihost/ros2_ws/src/orbvi_image_proc/include host/ros2_ws/src/orbvi_image_proc/test/test_nv12_view_portable.cpp /Fobuild-native-nv12/board-stubs/ /Fe"$build/test-view.exe"
if errorlevel 1 exit /b 1
"$build/test-view.exe"
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /utf-8 /I"$compat" /Ihost/tests/native_compat /Iprotocol/include /Ihost/include /Iboard/include board/src/parallel_image_processor.cpp board/src/raw10_codec.cpp board/src/wire_encoder.cpp protocol/src/protocol.cpp protocol/src/raw10.cpp protocol/src/stream_parser.cpp board/tests/test_parallel_image_processor.cpp /Fobuild-native-nv12/board-stubs/ /Fe"$build/test-parallel.exe"
if errorlevel 1 exit /b 1
"$build/test-parallel.exe"
exit /b %errorlevel%
"@
Set-Content "$build/test.cmd" $commands
Push-Location $root
try {
  & cmd.exe /c "`"$build/test.cmd`""
  if ($LASTEXITCODE -ne 0) { throw "Native board stub tests failed ($LASTEXITCODE)" }
} finally { Pop-Location }

