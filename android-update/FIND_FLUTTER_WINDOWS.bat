@echo off
rem Called by the other scripts. Intentionally exports TOOLCART_FLUTTER.
if defined TOOLCART_FLUTTER if exist "%TOOLCART_FLUTTER%" exit /b 0
set "TOOLCART_FLUTTER=%FLUTTER_BAT%"
if defined TOOLCART_FLUTTER if exist "%TOOLCART_FLUTTER%" exit /b 0
set "TOOLCART_FLUTTER="
for /f "delims=" %%F in ('where flutter.bat 2^>nul') do if not defined TOOLCART_FLUTTER set "TOOLCART_FLUTTER=%%F"
if defined TOOLCART_FLUTTER exit /b 0
for %%F in ("C:\src\flutter\bin\flutter.bat" "C:\flutter\bin\flutter.bat" "%USERPROFILE%\develop\flutter\bin\flutter.bat" "%USERPROFILE%\OneDrive\Desktop\New folder\flutter_windows_3.47.6-stable\flutter\bin\flutter.bat") do if exist "%%~F" if not defined TOOLCART_FLUTTER set "TOOLCART_FLUTTER=%%~F"
if defined TOOLCART_FLUTTER exit /b 0
echo Flutter was not found. Enter the full path to flutter.bat without quotes.
echo Example: C:\src\flutter\bin\flutter.bat
set /p "TOOLCART_FLUTTER=Flutter path: "
if not defined TOOLCART_FLUTTER exit /b 1
if not exist "%TOOLCART_FLUTTER%" exit /b 1
exit /b 0
