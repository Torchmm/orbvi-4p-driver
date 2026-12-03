$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$build=Join-Path $root 'build-native-time'
New-Item -ItemType Directory -Force $build | Out-Null
$source=Get-Content -Raw "$root/board/src/time_metadata_service.cpp"
$begin=$source.IndexOf('std::string ntpq_output(')
$end=$source.IndexOf('orbvi::timesync::PpsAssertRecord read_pps(', $begin)
if($begin -lt 0 -or $end -le $begin) { throw 'production query function not found' }
$fixture=Get-Content -Raw "$root/board/tests/test_ntpq_query_native.cpp"
Set-Content "$build/test-query.cpp" ($fixture+"`n"+$source.Substring($begin,$end-$begin))
$commands=@"
@echo off
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /utf-8 "$build/test-query.cpp" /Fo"$build/test-query.obj" /Fe"$build/test-query.exe"
if errorlevel 1 exit /b 1
"$build/test-query.exe"
exit /b %errorlevel%
"@
Set-Content "$build/test-query.cmd" $commands
& cmd.exe /c "`"$build/test-query.cmd`""
if($LASTEXITCODE -ne 0) { throw "Query cleanup test failed ($LASTEXITCODE)" }
