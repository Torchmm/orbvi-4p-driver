@echo off
setlocal
cd /d "%~dp0..\..\.."
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
if not exist build-native-time mkdir build-native-time
cd build-native-time
cl /nologo /std:c++17 /EHsc /W4 /I..\protocol\include ..\host\tests\test_ntpd_observer.cpp ..\protocol\src\ntpd_observer.cpp ..\protocol\src\clock_sync.cpp ..\protocol\src\gnss_observer.cpp /Fe:test_ntpd_observer.exe
if errorlevel 1 exit /b 1
test_ntpd_observer.exe
exit /b %errorlevel%
