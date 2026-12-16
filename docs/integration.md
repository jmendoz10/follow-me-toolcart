# Follow Me Toolcart — integrated camera following

This package combines the current Android app and ESP32 firmware with C920 marker following on the Raspberry Pi 4. Camera Tracking now sends movement requests through the existing SharkBus control state machine.

See [the repository README](../README.md) for build instructions. Use the default app in `phone/` for this firmware.

## Calibrate the following distance

Keep the motor controller off during calibration. With the C920 mounted in its final position, place the six-inch marker ID 0 facing the camera, centered, **4.5 feet from the camera lens**.

```bash
cd /home/followme/cart_tracker
python3 follow_camera.py --calibrate
```

Press **C** in the camera window. Hold the marker still while 30 valid measurements are collected. The program saves `camera_calibration.json` and exits. It requests MJPEG 1280 × 720 at 30 FPS and saves the actual frame dimensions with the calibration. Runtime requires those same dimensions. Press Q to cancel.

The program uses the average of all four detected marker edges for both calibration and following. Repeat calibration if the camera, marker, focus, capture settings, or mounting changes. Hold the marker facing the camera while following. Width-based distance is approximate and is affected by marker angle.

## Verify the USB path

With the controller still off, run:

```bash
python3 follow_camera.py --preview
```

The camera window should display **ACK OK** as the ESP32 acknowledges camera replies. The preview sends neutral requests. If it remains on WAITING FOR CAMRX, check the firmware upload, USB port, baud rate, and that another serial program has released the port. Press Q to exit.

## First movement test

Secure the unoccupied base with its drive wheels clear of the floor and have the physical power disconnect accessible. Run:

```bash
python3 follow_camera.py
```

Connect the app, power the controller on, then select **Camera Tracking**. Three fresh target observations enable following. Move the marker farther away, toward the camera, and to each side. Confirm that the wheel response turns toward the marker, the forward request falls as the marker approaches the calibrated distance, and Stop cancels motion. If left/right response is reversed, stop the session and restart the Pi program with `--invert-turn` before repeating the check.

Cover the marker and confirm stopping and automatic reacquisition. Disconnect the Pi USB link and verify expiry stopping. Check sensor stopping with ultrasonic protection enabled. Validate actual stopping distance, steering response, and independent stopping before trying a floor-following test.

## Following behavior

- Target is ArUco ID 0 in DICT_4X4_50. Multiple visible copies of ID 0 are treated as ambiguous and produce a lost-target observation.
- Camera mode uses controller speed level 1, forward joystick requests capped at 35%, and steering capped at 15%. The earlier 0.35-to-100% rescaling is removed. These are command percentages, not measured vehicle speeds.
- The distance controller has a 5% marker-width dead band. It slows as it approaches the calibrated target and stops slightly farther than the nominal distance. There is no reverse request or turn in place.
- ESP32 forward acceleration is limited to 20 percentage points per second. Normal deceleration is limited to 100 percentage points per second. Steering changes are limited to 40 percentage points per second.
- Brief marker loss holds the prior target request for at most 250 ms after the last accepted detection, then ramps it toward zero. Three consecutive fresh detected observations allow automatic reacquisition. At the nominal 10 Hz exchange, this takes roughly 0.2–0.3 seconds.
- A missing USB response for 400 ms causes a neutral request through the existing stop exchange. Fresh target observations can recover this tracking interruption automatically if no other restriction was latched.
- App Stop, OFF, quitting the Pi program, phone Bluetooth disconnection during Camera mode, motor faults, and obstacle stops pause camera following. Clear the cause, select Phone, then select Camera Tracking again to deliberately restart. Normal target loss requires no app Resume action.
- Camera mode selection resets speed to 1. The motor-frame output enforces speed level 1 throughout camera following.

The supplied ultrasonic protection default is ON after ESP32 reboot, matching the latest app update. Its app switch can bypass slowdown and stop restrictions while the drive request is stopped. Sensor sampling continues. Use preview mode for camera diagnostics. Bypassed readings provide no obstacle-based movement restriction.

## Communication and validation

The ESP32 sends `CAMQ token` queries. The Pi replies with `CAM2 token frame_id detected steering_percent forward_percent` and receives `CAMRX` acknowledgments. Replies must match an outstanding query within 250 ms. Duplicate frame IDs cannot refresh the command lease. Pi frames older than 150 ms receive no movement response. Old Sam telemetry messages are superseded by this matched protocol.

The independent capture thread keeps USB handling responsive if camera reads stall. Camera failure or quitting sends `CAMFAULT`, which pauses following. A failed USB write is covered by ESP32 response expiry.

These timing limits govern command generation. They do not establish the cart's physical braking distance. Hardware validation and final tuning remain necessary. See `validation.md` for the checks performed on this package.
