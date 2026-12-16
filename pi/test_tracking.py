import unittest
from tracking_control import calibration_width, command, response


class TrackingTests(unittest.TestCase):
    def test_calibration_uses_stable_measurements(self):
        self.assertEqual(calibration_width([98, 100, 102] * 10), 100)
        for samples in ([100] * 29, [100] * 29 + [150], [float('nan')] * 30):
            with self.assertRaises(ValueError):
                calibration_width(samples)

    def test_controller_limits_and_distance(self):
        for width in (1, 25, 50, 75, 95, 100, 150):
            for offset in range(-640, 641, 10):
                x, y = command(width, offset, 1280, 100)
                self.assertGreaterEqual(y, 0)
                self.assertLessEqual(y, 35)
                self.assertLessEqual(abs(x), 15)
                self.assertLessEqual(abs(x) * 4, y * 3)
                self.assertEqual(command(width, offset, 1280, 100, True), (-x, y))
                if width >= 95:
                    self.assertEqual((x, y), (0, 0))
        self.assertGreater(command(50, 0, 1280, 100)[1], command(90, 0, 1280, 100)[1])

    def test_protocol_only_uses_recent_frames(self):
        sample = dict(frame_id=5, captured_at=10, marker_width=50, x_error=0, size=(1280, 720))
        self.assertEqual(response(12, sample, 100, 10.05), 'CAM2 12 5 1 0 35\n')
        self.assertEqual(response(12, sample, 100, 10.05, preview=True), 'CAM2 12 5 0 0 0\n')
        self.assertIsNone(response(12, sample, 100, 10.2))
        sample['marker_width'] = None
        self.assertEqual(response(12, sample, 100, 10.05), 'CAM2 12 5 0 0 0\n')
        self.assertEqual(command(float('nan'), 0, 1280, 100), (0, 0))


if __name__ == '__main__':
    unittest.main()
