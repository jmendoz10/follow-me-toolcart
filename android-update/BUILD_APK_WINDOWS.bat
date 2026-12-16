@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0sharkchair_remote" || goto fail
if not exist "pubspec.yaml" goto fail
call "%~dp0FIND_FLUTTER_WINDOWS.bat"
if errorlevel 1 goto fail
call "%TOOLCART_FLUTTER%" --version
if errorlevel 1 goto fail
call "%TOOLCART_FLUTTER%" pub get
if errorlevel 1 goto fail
call "%TOOLCART_FLUTTER%" test
if errorlevel 1 goto fail
call "%TOOLCART_FLUTTER%" build apk --debug
if errorlevel 1 goto fail
if not exist "build\app\outputs\flutter-apk\app-debug.apk" goto fail
copy /Y "build\app\outputs\flutter-apk\app-debug.apk" "%~dp0FollowMeToolcart-v1.0.1-debug.apk" >nul
if errorlevel 1 goto fail
echo.
echo BUILD SUCCESS: %~dp0FollowMeToolcart-v1.0.1-debug.apk
popd
if /I not "%~1"=="--no-pause" pause
exit /b 0
:fail
echo.
echo BUILD FAILED. No new APK is confirmed by this run.
echo Any APK from an earlier run may be stale. Read the first error above.
echo Run CHECK_SETUP_WINDOWS.bat and review READ_ME_FIRST.md.
if /I not "%~1"=="--no-pause" pause
exit /b 1
