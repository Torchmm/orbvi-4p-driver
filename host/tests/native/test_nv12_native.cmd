@echo off
setlocal
cd /d "%~dp0..\..\.."
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
if not exist build-native-nv12 mkdir build-native-nv12
cd build-native-nv12
cl /nologo /std:c++17 /EHsc /W4 /I..\protocol\include /I..\host\include /I..\board\include /I..\host\ros2_ws\src\orbvi_4p_driver\include ..\host\tests\test_nv12_transport.cpp ..\protocol\src\protocol.cpp ..\protocol\src\raw10.cpp ..\host\ros2_ws\src\orbvi_4p_driver\src\core.cpp ..\board\src\wire_encoder.cpp /Fe:test_nv12_transport.exe
if errorlevel 1 exit /b 1
test_nv12_transport.exe
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /w /I..\protocol\include /I..\host\include /I..\board\include ..\protocol\tests\test_stream_parser.cpp ..\protocol\src\protocol.cpp ..\protocol\src\stream_parser.cpp /Fe:test_stream_parser.exe
if errorlevel 1 exit /b 1
test_stream_parser.exe
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /w /I..\protocol\include /I..\host\include /I..\board\include ..\protocol\tests\test_image_group_queue.cpp ..\protocol\src\protocol.cpp ..\protocol\src\stream_parser.cpp /Fe:test_image_group_queue.exe
if errorlevel 1 exit /b 1
test_image_group_queue.exe
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /w /I..\protocol\include /I..\host\include /I..\board\include ..\board\tests\test_wire_encoder.cpp ..\board\src\wire_encoder.cpp ..\protocol\src\protocol.cpp ..\protocol\src\stream_parser.cpp ..\protocol\src\control_protocol.cpp ..\protocol\src\device_control.cpp /Fe:test_wire_encoder.exe
if errorlevel 1 exit /b 1
test_wire_encoder.exe
if errorlevel 1 exit /b 1
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0test_nv12_board_native.ps1"
exit /b %errorlevel%
