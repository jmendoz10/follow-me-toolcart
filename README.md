# Follow-Me Tool Cart

University of Toledo · EECS 4020 senior design

The cart uses a salvaged powered wheelchair controller to drive a tracked chassis. An ESP32 translates commands from an Android phone, an analog joystick or a Raspberry Pi into SharkBus messages. Only one source controls motion at a time.

**Prototype status.** Start with the host tests below. These tests simulate peripherals and cannot verify braking, wiring or motion on the assembled cart. Keep motor power disconnected while checking software and connections. The 20 cm obstacle stop threshold does not establish the project's 2 ft clearance target. The app can disable obstacle limits.

## Source map

| Component | Entry point | Interface |
| --- | --- | --- |
| ESP32 firmware | [src/main.cpp](src/main.cpp), [include](include) | SharkBus over RS-485, 38,400 baud, 8N2. Nominal 20 ms command interval. |
| Android remote | [phone/lib/main.dart](phone/lib/main.dart) | Bluetooth Low Energy, device name SharkChair. |
| Analog joystick | [include/JoystickInput.h](include/JoystickInput.h) | GPIO34 and GPIO35, center calibration and dead zone. |
| Raspberry Pi 4 | [pi/follow_camera.py](pi/follow_camera.py) | C920 marker tracking and USB serial at 921,600 baud. |
| Arduino UNO R4 Minima | [Three-sensor sketch](arduino/Uno_Three_Ultrasonics_UART/Uno_Three_Ultrasonics_UART.ino) | Two front sensors and one rear sensor. Serial1 sends checksummed US1 readings at 9,600 baud. |

## Run without hardware

From the repository root on Linux with Bash, Python 3 and g++ with sanitizer support, run

```bash
cmp include/SensorProtocol.h arduino/Uno_Three_Ultrasonics_UART/SensorProtocol.h
bash tests_host/run.sh
python3 -m unittest discover -s pi -p 'test_*.py' -v
```

GitHub Actions runs these checks on pushes and pull requests. The C++ tests cover input selection, motion limits, camera timing, sensor faults and outgoing controller messages. Python tests cover calibration, command limits and frame age.

## Build each component

- **ESP32.** Open the repository root in VS Code with PlatformIO. Run `pio run -e esp32dev`. The [PlatformIO configuration](platformio.ini) pins the Espressif platform to 6.9.0.
- **Arduino.** Open the linked sketch in Arduino IDE, select UNO R4 Minima and choose Verify. Keep its local SensorProtocol.h identical to the copy in include/.
- **Android.** Open phone/ with Flutter and an Android SDK installed. Run `flutter pub get`, then `flutter build apk --debug`. This app uses the integration package's main.dart with the Android project files from the later Flutter archive.
- **Pi.** Copy pi/ to the Pi and use a Python environment with pyserial and OpenCV with ArUco support. Check with `python3 -c "import cv2, serial; print(cv2.aruco)"`. See [calibration and preview](docs/integration.md) for the camera and serial setup. Keep the machine-specific calibration file local.

## Version notes

The base firmware, camera code, app entry point and host tests come from Follow_Me_Toolcart_Camera_Integration.zip. The Arduino sender comes from Three_Sensor_UART_Test.zip. Its protocol header matches the ESP32 copy byte for byte.

[android-update/](android-update/) preserves the separate Flutter Android v1.0.1 candidate and its Windows build helpers. Its notes reference Toolcart_Complete_Update.zip, which was unavailable during assembly. The base firmware enforces level 1 in camera mode. Do not assume that the updated app's camera speed controls change this limit. Use phone/ for the base project.

[Original validation notes](docs/validation.md) describe the integration archive. The host checks were repeated during repository assembly. Target builds, installation and end-to-end hardware operation remain unverified.
