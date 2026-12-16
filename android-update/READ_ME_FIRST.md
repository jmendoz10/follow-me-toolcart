# Follow Me Toolcart: Flutter to Android phone

Your uploaded app is already written in Flutter. This package adds Windows setup,
build, and USB installation helpers plus a VS Code workspace. The app source,
Bluetooth protocol, permissions, dependency lockfile, Android build settings,
and application ID are unchanged. The original update notes are included separately.

## Fastest route if Flutter is already installed

1. Extract the entire ZIP to a normal local folder, for example
   `C:\Projects\FollowMeToolcart`. Do not run scripts inside the ZIP viewer.
2. On the Android phone, enable Developer options and USB debugging. On Samsung,
   Settings > About phone > Software information > tap Build number seven times;
   then Settings > Developer options > USB debugging.
3. Connect the phone with a USB DATA cable, unlock it, and accept the computer's
   USB debugging prompt.
4. Double-click `INSTALL_ON_ANDROID_WINDOWS.bat`.
5. It lists devices. Enter your Android phone's device ID exactly as shown.
   The ID is the value after the phone name in `flutter devices`, not the model name.
6. The script gets dependencies, runs the existing protocol tests, builds a debug
   APK, and installs that build on the selected phone. Keep the phone connected.
7. Once it says INSTALL SUCCESS, open **Follow Me Toolcart** on the phone and
   allow its Bluetooth/Nearby devices permission requests.

The first build requires internet access and can take several minutes. The script
stops if dependency resolution, tests, compilation, or installation fails. It does
not install Flutter or Android Studio for you.

## If this computer has never used Flutter

1. Install Flutter using https://docs.flutter.dev/install and add its `bin` folder
   to PATH. Installing only the editor extension is not enough.
2. Install Android Studio and its Android SDK tools using
   https://docs.flutter.dev/platform-integration/android/setup . Include the SDK
   platform, Build-Tools, Platform-Tools, Command-line Tools, and the NDK/CMake
   components requested by the project/toolchain.
3. Open a new terminal and run `flutter doctor --android-licenses`. Review and
   accept the required licenses. Then run `flutter doctor -v` and resolve Android
   toolchain errors. You do not need Visual Studio's Windows desktop toolchain.
4. Run `CHECK_SETUP_WINDOWS.bat` and follow the phone steps above.

Use the working Flutter installation from your previous app build if available.
The old package referred to Flutter 3.47.6; this package retains its Gradle and
plugin settings. Compatibility with other SDK versions has not been build-tested
here. The preserved dependency lockfile requires Dart 3.11 or later (below 4.0).
If dependency solving or Gradle fails, keep the first error and the output of
`flutter --version` for troubleshooting; do not replace the app with a blank project.

If Flutter is not on PATH, the scripts check common install locations, then ask
for the complete path to `flutter.bat`, such as `C:\src\flutter\bin\flutter.bat`.

## Open and run in VS Code instead

Install the Flutter extension, then open `Follow_Me_Toolcart.code-workspace`.
Or use File > Open Folder and select **sharkchair_remote**, the folder containing
`pubspec.yaml`. Select the connected Android phone in VS Code and press F5.

Manual commands, inside `sharkchair_remote`:

```text
flutter pub get
flutter test
flutter devices
flutter run -d YOUR_PHONE_DEVICE_ID
```

Replace `YOUR_PHONE_DEVICE_ID` with the actual ID. `flutter run` builds, installs,
and starts the app with a debugging session. The double-click installer installs
without opening a debugging session.

## Build an APK to transfer or send to someone

Double-click `BUILD_APK_WINDOWS.bat`. After BUILD SUCCESS, the new
`FollowMeToolcart-v1.0.1-debug.apk` is next to the script. Transfer that APK to an
Android phone, open it, and allow installation from the app you used to open it
if Android asks. The recipient needs the APK, not Flutter or the whole source ZIP.

Manual equivalent:

```text
flutter pub get
flutter test
flutter build apk --debug
```

Build output: `sharkchair_remote/build/app/outputs/flutter-apk/app-debug.apk`.

## Troubleshooting

- Phone missing or unauthorized: unlock it, accept the USB prompt, try a data
  cable/another port, and install your phone manufacturer's Windows USB driver.
  Rerun `flutter devices`. Select a physical Android phone for cart BLE use.
- Flutter not recognized: reopen the terminal after updating PATH or give the
  script the full `flutter.bat` path when requested.
- SDK/licenses missing: use Android Studio SDK Manager and
  `flutter doctor --android-licenses`.
- App cannot update: the same Android application ID requires the same signing
  key for an in-place update. Prefer the original build computer and user account.
  If Android reports a signature mismatch, retain the old APK and any needed app
  data before deciding whether to uninstall the old app manually. Uninstalling
  clears its local data. These scripts do not issue an automatic uninstall command.
- A failed build does not replace an APK left from an earlier successful run.
  Only use the APK after this run prints BUILD SUCCESS.
- A successful install does not prove Bluetooth communication or cart behavior;
  those need testing with your ESP32. Keep the existing cart bench-test procedure
  in ORIGINAL_UPDATE_NOTES.md.

## Scope and verification

This is for a Windows computer installing to an **Android phone**. The existing
other-platform source folders remain included, but these helpers target Android.
An iPhone requires a separate iOS build/signing workflow on macOS with Xcode.

No app Dart code or Android configuration was changed. Package contents and source
preservation were checked. This workspace has no Flutter/Dart SDK, Android SDK,
or Windows batch runtime, so Flutter tests, APK compilation, Windows script
execution, and phone installation were not run here. The existing five protocol
tests run on your computer before either helper builds the APK. No APK is included.

Official references:
- https://docs.flutter.dev/install
- https://docs.flutter.dev/platform-integration/android/setup
- https://docs.flutter.dev/reference/flutter-cli
