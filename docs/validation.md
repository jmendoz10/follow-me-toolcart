# Validation — 2026-12-10

Automated checks passed for the integrated source.

The C++ harness compiles actual `src/main.cpp` with mocked Arduino, BLE, serial and FreeRTOS interfaces, using C++11, warnings as errors, AddressSanitizer and UndefinedBehaviorSanitizer. Results are in `tests_host/last_result.txt`.

The new camera checks cover actual outgoing motor frames, 35% command scaling, speed-level enforcement, mode ownership, target loss and automatic reacquisition, USB expiry, STOP/OFF priority, obstacle-stop latching, stale motor feedback, phone disconnection, expired query tokens, duplicate camera frames, malformed input, serial command parsing and timer wraparound. Existing app, onboard joystick, ultrasonic switching and sensor processing tests also pass.

Python checks exercise stable calibration, speed and steering bounds over a range of marker positions, target-distance stopping, reversed steering configuration, packet encoding, preview neutral requests and stale-frame rejection. Python syntax compilation also passed.

Run the host checks with:

```bash
bash tests_host/run.sh
python3 -m unittest discover -s pi -p 'test_*.py' -v
```

The Android screen changes were source-reviewed. Flutter/Dart and the ESP32 target toolchain were unavailable, so target firmware compilation, Flutter analysis and APK compilation have not been performed here. No C920, Raspberry Pi or actual drivetrain was connected. Capture negotiation, autofocus effects, camera latency, BLE behavior, real control response and stopping distance remain hardware checks.
