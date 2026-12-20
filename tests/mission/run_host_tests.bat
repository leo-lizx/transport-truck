@echo off
setlocal
set "REPO=%~dp0..\.."
for /f "usebackq tokens=*" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
if not defined VSROOT (echo MSVC not found & exit /b 1)
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%TEMP%\transport-mission-host-tests"
if not exist "%OUT%" mkdir "%OUT%"
pushd "%OUT%" || exit /b 1
set "CODE=%REPO%\project\code"
rem Hardware stubs live in test_mission.c. Keep the board's GBK-only SDK outside MSVC.
for %%f in (zf_common_typedef.h zf_common_headfile.h zf_driver_uart.h) do type nul > "%%f"
cl /nologo /W4 /WX /TC /utf-8 /I"%CODE%" /I"%OUT%" /I"%REPO%\tests\stepper\stubs" ^
 "%REPO%\tests\mission\test_mission.c" "%CODE%\mission_ctrl.c" "%CODE%\app_servo_test.c" "%CODE%\mission_log.c" "%CODE%\line_track.c" "%CODE%\line_follow.c" ^
 /Fe:test_mission.exe || (popd & exit /b 2)
test_mission.exe || (popd & exit /b 3)
popd
exit /b 0
