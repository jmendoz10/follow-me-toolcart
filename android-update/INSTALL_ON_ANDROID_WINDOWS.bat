@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0sharkchair_remote" || goto fail
call "%~dp0FIND_FLUTTER_WINDOWS.bat"
if errorlevel 1 goto fail
echo Connect your Android phone by USB and unlock it.
echo Enable USB debugging and accept Allow USB debugging on the phone.
echo.
call "%TOOLCART_FLUTTER%" devices
if errorlevel 1 goto fail
echo.
echo Copy the device ID for your ANDROID PHONE from the list above.
echo Do not choose Windows, Chrome, or an emulator for cart Bluetooth use.
echo If no Android phone appears, close this window and read READ_ME_FIRST.md.
set "TOOLCART_DEVICE="
set /p "TOOLCART_DEVICE=Android phone device ID: "
if not defined TOOLCART_DEVICE goto fail
call "%~dp0BUILD_APK_WINDOWS.bat" --no-pause
if errorlevel 1 goto fail
call "%TOOLCART_FLUTTER%" install --debug -d "%TOOLCART_DEVICE%"
if errorlevel 1 goto fail
echo.
echo INSTALL SUCCESS. Open Follow Me Toolcart on your phone.
echo The APK is also saved next to this script for sharing.
popd
pause
exit /b 0
:fail
echo.
echo Installation was not completed. Read the first error above.
echo Run CHECK_SETUP_WINDOWS.bat or see READ_ME_FIRST.md.
pause
exit /b 1
