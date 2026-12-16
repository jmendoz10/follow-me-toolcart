@echo off
setlocal EnableExtensions DisableDelayedExpansion
call "%~dp0FIND_FLUTTER_WINDOWS.bat"
if errorlevel 1 goto missing
call "%TOOLCART_FLUTTER%" --version
call "%TOOLCART_FLUTTER%" doctor -v
call "%TOOLCART_FLUTTER%" devices
echo.
echo Review Flutter and Android toolchain issues above.
echo Visual Studio and Chrome are not needed to build this Android app.
echo For SDK licenses, run: flutter doctor --android-licenses
pause
exit /b 0
:missing
echo Install Flutter first: https://docs.flutter.dev/install
pause
exit /b 1
