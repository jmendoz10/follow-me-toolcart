# Follow Me Toolcart — Android update v1.0.1 (debug bench candidate)

This project was derived from the uploaded `sharkchair_remote.zip` original Flutter source, not from a binary patch. It retains the existing application ID (`com.example.sharkchair_remote`), Flutter dependencies, Android permissions, BLE UUIDs and command format. Generated caches, old APKs and local machine paths were omitted. The original upload is unchanged.

## Build and install

1. Extract the ZIP completely on the Windows computer you used to build the existing app.
2. Double-click `BUILD_APK_WINDOWS.bat`. It locates Flutter on PATH or at the original Flutter installation path, or prompts for your flutter.bat location. It gets dependencies, runs the included Flutter protocol tests, and builds a debug APK. It copies a successful build to `FollowMeToolcart-v1.0.1-debug.apk` next to the script.
3. Transfer that APK to your phone and install it. Android normally allows an in-place update if the original and new APK use the same debug signing key; use the original build computer/account. If signing differs, Android may require uninstalling the old app before installation (this clears local app data; retain the old APK as a backup). Do not install an old APK from the original project's build folder by mistake.

Manual equivalent (from the extracted `sharkchair_remote` folder):

```
flutter pub get
flutter test test/widget_test.dart
flutter build apk --debug
```

Output: `build/app/outputs/flutter-apk/app-debug.apk`.

## Changes

- Speed buttons enabled at stationary CAMERA WAIT, CAM READY, TARGET LOST, and CAM PAUSED states; all five levels supported, confirmed by ESP32 status. Moving, centering, faulted, restricted and powered-off states remain blocked. Firmware can reject any request if motor state changes; a request is not a confirmed speed change.
- Automatic APP neutral releases are scoped to the mode-generation that scheduled them. A stale automatic release cannot be written after a newer camera mode request. Explicit STOP, lifecycle stop and watchdog neutral commands are not suppressed.
- Pending mode selection issues bounded read-only `Z` status probes (first after 350 ms, then at most every 500 ms; one outstanding). Mode confirmation uses the BLE status header, including CAMERA WAIT/TARGET LOST, not an ArUco detection. No automatic camera rearm or repeated MODE requests.
- The original 1-second feedback watchdog and 2-second mode confirmation watchdog remain enabled. A feedback timeout clears the pending mode so it cannot generate a second timeout stop. A status timeout no longer looks like a confirmed link disconnect. Genuine BLE loss, explicit STOP and background neutral behavior are retained.
- Tap the information icon in the top bar for connection diagnostics. The dialog shows the actual BLE state, most recent raw report, accepted/rejected report counters, requested/confirmed mode and speed, and the last 30 events, including disconnect events and neutral reasons. Capture this immediately after a failure (it is an in-memory snapshot). ESP32 serial `BLE DISCONNECTED` and `ESP32 RESET_REASON` logs distinguish disconnect from reboot.
- No change to motor control or Raspberry Pi forward-displacement limit. App level 5 does not imply 100% motor speed or a validated travel speed.

## Compatibility and bench validation

Use with the previously delivered `Toolcart_Complete_Update.zip` ESP32 and Pi files. This Android ZIP changes only the app. No new flash or Pi software replacement is needed if that package is already installed. Start the Pi preview worker before connecting the phone. With motor power disconnected, verify that the app connects and reports correctly. With the unoccupied cart secured, tracks raised and independent disconnect accessible, power the controller; verify neutral-only switching Phone → Camera → Joystick → Camera and test app speed changes while stopped. Confirm STOP/OFF and communication-loss stops before any movement test. Do not operate near people or on the floor until speed, sensing and stopping distance are validated. Keep the app in the foreground.

If Bluetooth fails, capture the app diagnostics and ESP32 serial output around the exact switch. `Controller feedback lost` is not a lost marker. A true BLE disconnect is a separate Android event. The underlying hardware cause has not been confirmed.

## Verification limits

Source and BLE command/status compatibility were reviewed against the supplied original app and prior updated firmware. Five Dart protocol tests are included for mode acknowledgements, levels 1–5, malformed packets, stationary gating and stale release protection. The container has no Flutter/Dart/Android SDK and SDK download fails DNS resolution, so neither Flutter tests nor APK compilation nor physical testing could be executed here. The script runs tests before building on your Windows computer. No APK is included, and the new source is not claimed to be physically validated.
