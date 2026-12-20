@echo off
rem Line host tests: builds real line_follow.c (mode 10) and line_track.c (mode 11), outputs to %TEMP%.
setlocal
set "REPO=%~dp0..\.."
for /f "usebackq tokens=*" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
if not defined VSROOT (echo MSVC not found & exit /b 1)
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul
set "OUT=%TEMP%\transport-line-host-tests"
if not exist "%OUT%" mkdir "%OUT%"
pushd "%OUT%"
set INC=/I"%REPO%\project\code"
cl /nologo /W4 /WX /utf-8 /TC %INC% "%REPO%\tests\line\test_line_follow.c" "%REPO%\project\code\line_follow.c" /Fe:test_line_follow.exe || (popd & exit /b 2)
test_line_follow.exe || (popd & exit /b 3)
cl /nologo /W4 /WX /utf-8 /TC %INC% /I"%REPO%\tests\line\stubs" "%REPO%\tests\line\test_line_track.c" ^
 "%REPO%\project\code\line_track.c" "%REPO%\project\code\line_follow.c" "%REPO%\project\code\chassis_pid.c" ^
 "%REPO%\project\code\chassis_mecanum.c" /Fe:test_line_track.exe || (popd & exit /b 4)
test_line_track.exe || (popd & exit /b 5)
popd
exit /b 0
