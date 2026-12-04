$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$build = Join-Path $root '.build-all/usb-control/native-publisher'
New-Item -ItemType Directory -Force $build | Out-Null
$source = Get-Content -Raw "$root/board/src/async_publisher.cpp"
$begin = $source.IndexOf('class FunctionFsInStream')
$end = $source.IndexOf('std::array<std::uint8_t, 16> random_session_id()', $begin)
$source = $source.Remove($begin, $end-$begin)
$begin = $source.IndexOf('std::array<std::uint8_t, 16> random_session_id()')
$end = $source.IndexOf('unsigned selected_frames', $begin)
$random = @'
std::array<std::uint8_t, 16> random_session_id() {
  static std::atomic<unsigned> serial{0}; std::array<std::uint8_t, 16> result{};
  const auto value = ++serial; result[0] = static_cast<std::uint8_t>(value);
  result[1] = static_cast<std::uint8_t>(value >> 8); return result;
}
'@
$source = $source.Remove($begin, $end-$begin).Insert($begin, $random+"`n")
$begin = $source.IndexOf('std::unique_ptr<ByteStream> make_unix_byte_stream(')
$end = $source.IndexOf('AsyncPublisher::AsyncPublisher(', $begin)
$factories = @'
std::unique_ptr<ByteStream> make_unix_byte_stream(std::chrono::milliseconds, SocketIoMode) { throw std::runtime_error("Linux transport excluded from native tests"); }
std::unique_ptr<ByteStream> make_inherited_unix_byte_stream(int, std::chrono::milliseconds, SocketIoMode) { throw std::runtime_error("Linux transport excluded"); }
std::unique_ptr<ByteStream> make_functionfs_in_stream(std::string) { throw std::runtime_error("Linux transport excluded"); }
'@
$source = $source.Remove($begin, $end-$begin).Insert($begin, $factories+"`n")
foreach ($header in @('fcntl.h','poll.h','sys/random.h','sys/socket.h','sys/un.h','sys/uio.h','unistd.h')) {
  $source = $source.Replace("#include <$header>", '')
}
# Only Linux transport/random are replaced. Production queueing, lookahead,
# sequence reservation, single writer and real std::thread workers are tested.
Set-Content -Encoding UTF8 "$build/publisher.cpp" $source
$commands = @"
@echo off
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /utf-8 /Ihost/tests/native_compat /Iprotocol/include /Iboard/include board/tests/test_async_publisher.cpp .build-all/usb-control/native-publisher/publisher.cpp board/src/wire_encoder.cpp board/src/parallel_image_processor.cpp board/src/raw10_codec.cpp protocol/src/protocol.cpp protocol/src/control_protocol.cpp protocol/src/device_control.cpp protocol/src/raw10.cpp protocol/src/stream_parser.cpp /Fo.build-all/usb-control/native-publisher/ /Fe.build-all/usb-control/native-publisher/test.exe
if errorlevel 1 exit /b 1
.build-all\usb-control\native-publisher\test.exe
rem Unhandled C++ failures can return a negative Windows exception code.
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /std:c++17 /EHsc /utf-8 /W4 /WX /Ihost/tests/native_compat /Iprotocol/include /Iboard/include board/tests/test_service_reply_startup.cpp .build-all/usb-control/native-publisher/publisher.obj .build-all/usb-control/native-publisher/wire_encoder.obj .build-all/usb-control/native-publisher/parallel_image_processor.obj .build-all/usb-control/native-publisher/raw10_codec.obj .build-all/usb-control/native-publisher/protocol.obj .build-all/usb-control/native-publisher/control_protocol.obj .build-all/usb-control/native-publisher/device_control.obj .build-all/usb-control/native-publisher/raw10.obj .build-all/usb-control/native-publisher/stream_parser.obj /Fo.build-all/usb-control/native-publisher/ /Fe.build-all/usb-control/native-publisher/test_service_reply_startup.exe
if errorlevel 1 exit /b 1
.build-all\usb-control\native-publisher\test_service_reply_startup.exe
exit /b %errorlevel%
"@
Set-Content -Encoding ASCII "$build/test.cmd" $commands
Push-Location $root
try {
  & cmd.exe /c "`"$build/test.cmd`""
  if ($LASTEXITCODE -ne 0) { throw "Publisher native tests failed ($LASTEXITCODE)" }
} finally { Pop-Location }
