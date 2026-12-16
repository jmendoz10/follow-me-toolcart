#!/usr/bin/env python3
"""C920 marker following with measured-distance calibration and ESP32 USB replies."""
import argparse
import json
import os
from pathlib import Path
import threading
import time

from tracking_control import calibration_width, command, response, FRAME_MAX_AGE


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibrate', action='store_true')
    parser.add_argument('--preview', action='store_true', help='Send only neutral camera replies')
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('camera_calibration.json'))
    parser.add_argument('--invert-turn', action='store_true')
    return parser.parse_args()


class Camera:
    def __init__(self, cv2, index):
        self.cv2 = cv2
        self.index = index
        self.sample = None
        self.error = None
        self.quit = threading.Event()
        self.thread = threading.Thread(target=self.capture, daemon=True)

    def capture(self):
        cv2 = self.cv2
        cap = None
        try:
            cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            cap.set(cv2.CAP_PROP_FPS, 30)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not cap.isOpened():
                raise RuntimeError('Could not open C920')
            detector = cv2.aruco.ArucoDetector(
                cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                cv2.aruco.DetectorParameters())
            frame_id = 0
            while not self.quit.is_set():
                captured_at = time.monotonic()  # Include time blocked in read/detection in age.
                ok, frame = cap.read()
                if not ok:
                    raise RuntimeError('Camera disconnected or frame capture failed')
                height, width = frame.shape[:2]
                corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
                marker_width = None
                x_error = 0
                if ids is not None:
                    matches = [i for i, value in enumerate(ids.flatten()) if int(value) == 0]
                    if len(matches) == 1:
                        index = matches[0]
                        pts = corners[index][0]
                        edges = [float(((pts[j] - pts[(j+1) % 4]) ** 2).sum()) ** 0.5 for j in range(4)]
                        marker_width = sum(edges) / 4
                        x_error = float(pts[:, 0].mean()) - width / 2
                        cv2.aruco.drawDetectedMarkers(frame, [corners[index]], ids[index:index+1])
                frame_id = (frame_id + 1) & 0xffffffff
                self.sample = dict(frame_id=frame_id, captured_at=captured_at, size=(width, height),
                                   marker_width=marker_width, x_error=x_error, image=frame)
        except Exception as exc:
            self.error = str(exc)
        finally:
            if cap is not None:
                cap.release()


def main():
    args = arguments()
    import cv2
    config = None
    if not args.calibrate:
        config = json.loads(args.config.read_text())
        target = float(config['target_width_px'])
        if not 1 < target < 1280 or config['marker_id'] != 0 or config['camera'] != args.camera:
            raise ValueError('Calibration does not match this camera/marker. Run --calibrate.')
    camera = Camera(cv2, args.camera)
    esp = None
    rx = bytearray()
    last_frame = None
    last_reply_frame = None
    last_ack = 0.0
    sample_count = 0
    window_start = time.monotonic()
    measured_fps = 0.0
    collect = False
    samples = []
    calibration_size = None
    window_open = False
    try:
        if not args.calibrate:
            import serial
            esp = serial.Serial(args.port, 921600, timeout=0, write_timeout=0.1, exclusive=True)
            time.sleep(2)
            esp.reset_input_buffer()
            esp.write(b'CAMSTATUS\n')
        camera.thread.start()
        print('Place marker ID 0 facing the camera, 4.5 ft from the lens. Press C to capture, Q to quit.'
              if args.calibrate else 'Camera link running. Select Camera Tracking in the app to follow. Q stops tracking.')
        while True:
            now = time.monotonic()
            if window_open and cv2.getWindowProperty('Follow Me Toolcart', cv2.WND_PROP_VISIBLE) < 1:
                break
            if camera.error:
                raise RuntimeError(camera.error)
            sample = camera.sample
            if sample is not None and config and list(sample['size']) != config['resolution']:
                raise RuntimeError('Capture resolution differs from calibration. Recalibrate.')
            if sample is not None and sample['frame_id'] != last_frame:
                last_frame = sample['frame_id']
                sample_count += 1
                if now - window_start >= 1:
                    measured_fps = sample_count / (now - window_start)
                    sample_count = 0
                    window_start = now
                valid = sample['marker_width'] is not None and now-sample['captured_at'] <= FRAME_MAX_AGE
                if collect:
                    if not valid or abs(sample['x_error']) > sample['size'][0] * .1:
                        samples = []
                    else:
                        if calibration_size != sample['size']:
                            calibration_size = sample['size']
                            samples = []
                        samples.append(sample['marker_width'])
                    if len(samples) >= 30:
                        try:
                            target = calibration_width(samples)
                        except ValueError as exc:
                            print(exc)
                            samples = []
                            collect = False
                        else:
                            saved = dict(marker_id=0, marker_inches=6, target_distance_ft=4.5,
                                         target_width_px=target, resolution=list(sample['size']),
                                         camera=args.camera, method='mean_four_edges')
                            args.config.parent.mkdir(parents=True, exist_ok=True)
                            temporary = args.config.with_suffix('.tmp')
                            temporary.write_text(json.dumps(saved, indent=2) + '\n')
                            os.replace(temporary, args.config)
                            print(f'Saved target {target:.2f} pixels at {sample["size"]} to {args.config}')
                            break
                view = sample['image'].copy()
                if config and valid:
                    x, y = command(sample['marker_width'], sample['x_error'], sample['size'][0],
                                   target, args.invert_turn)
                    distance = 4.5 * target / sample['marker_width']
                    line = f'Estimated distance {distance:.2f} ft | request X={x}% Y={y}%'
                else:
                    line = f'Calibration samples {len(samples)}/30' if collect else 'Marker detected' if valid else 'Target lost'
                cv2.putText(view, line, (15,30), cv2.FONT_HERSHEY_SIMPLEX, .65, (0,255,0), 2)
                ack = 'ACK OK' if now-last_ack < 1 else 'WAITING FOR CAMRX'
                mode = 'CALIBRATION' if args.calibrate else 'NEUTRAL PREVIEW' if args.preview else 'FOLLOW REQUESTS'
                cv2.putText(view, f'{mode} | {ack} | processed {measured_fps:.1f} FPS',
                            (15,60), cv2.FONT_HERSHEY_SIMPLEX, .6, (0,255,255), 2)
                cv2.imshow('Follow Me Toolcart', view)
                window_open = True
            if sample is not None and now - sample['captured_at'] > FRAME_MAX_AGE:
                stale_view = sample['image'].copy()
                cv2.putText(stale_view, 'CAMERA FRAME STALE - waiting for fresh capture',
                            (15,30), cv2.FONT_HERSHEY_SIMPLEX, .65, (0,0,255), 2)
                cv2.imshow('Follow Me Toolcart', stale_view)
                window_open = True
            # The capture thread may stall. USB service continues, but stale frames get no replies.
            if esp:
                rx.extend(esp.read(min(esp.in_waiting, 4096)))
                while b'\n' in rx:
                    raw, _, rest = rx.partition(b'\n')
                    rx = bytearray(rest)
                    line = raw.decode('ascii', errors='replace').strip()
                    if line.startswith('CAMQ '):
                        try:
                            token = int(line.split()[1])
                        except (ValueError, IndexError):
                            continue
                        if not 0 <= token <= 0xffffffff or sample is None:
                            continue
                        if sample['frame_id'] == last_reply_frame:
                            continue
                        packet = response(token, sample, target, time.monotonic(), args.preview, args.invert_turn)
                        if packet:
                            esp.write(packet.encode('ascii'))
                            last_reply_frame = sample['frame_id']
                    elif line.startswith('CAMRX '):
                        last_ack = time.monotonic()
                    elif line.startswith(('CAMSTATUS', 'Remote:', 'Mode=')):
                        print(line)
                if len(rx) > 4096:
                    rx.clear()
            key = cv2.waitKey(1) & 0xff
            if key == ord('q'):
                break
            if key == ord('c') and args.calibrate:
                collect = True
                samples = []
                calibration_size = None
            time.sleep(.005)
    finally:
        if esp:
            try:
                esp.write(b'CAMFAULT\n')
            except Exception:
                pass  # ESP32's independent expiry still stops an interrupted link.
            esp.close()
        camera.quit.set()
        if camera.thread.is_alive():
            camera.thread.join(timeout=1)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
