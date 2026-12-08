@echo off
setlocal
cd /d "%~dp0..\..\.."
if exist "C:\VS2022Community\VC\Auxiliary\Build\vcvars64.bat" (
  call "C:\VS2022Community\VC\Auxiliary\Build\vcvars64.bat" >nul
) else (
  call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
)
if errorlevel 1 exit /b 1
if not exist build-native-external-time mkdir build-native-external-time
cd build-native-external-time
cl /nologo /std:c++17 /EHsc /W4 /utf-8 /I..\protocol\include /I..\board\include /I..\host\ros2_ws\src\orbvi_4p_driver\include ..\host\ros2_ws\src\orbvi_4p_driver\test\test_external_time_native.cpp ..\host\ros2_ws\src\orbvi_4p_driver\src\core.cpp ..\protocol\src\protocol.cpp ..\protocol\src\raw10.cpp ..\protocol\src\stream_parser.cpp ..\board\src\wire_encoder.cpp ..\board\src\time_metadata_mapper.cpp ..\protocol\src\clock_sync.cpp ..\protocol\src\session_identity.cpp ..\protocol\src\board_clock_sync.cpp /Fe:test_external_time_native.exe
if errorlevel 1 exit /b 1
test_external_time_native.exe
if not "%errorlevel%"=="0" exit /b %errorlevel%
cl /nologo /std:c++17 /EHsc /W4 /utf-8 /I..\protocol\include /I..\board\include ..\board\tests\test_time_metadata_mapper.cpp ..\board\src\time_metadata_mapper.cpp ..\protocol\src\clock_sync.cpp ..\protocol\src\session_identity.cpp ..\protocol\src\board_clock_sync.cpp /Fe:test_time_metadata_mapper.exe
if errorlevel 1 exit /b 1
test_time_metadata_mapper.exe
exit /b %errorlevel%
