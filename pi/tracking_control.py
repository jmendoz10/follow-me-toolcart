"""Pure tracking calculations shared by the Pi program and host checks."""
import math
import statistics

MAX_FORWARD = 35
MAX_TURN = 15
FRAME_MAX_AGE = 0.15


def command(marker_width, x_error, image_width, target_width, invert_turn=False):
    """Return bounded (steering, forward) joystick percentages."""
    values = (marker_width, x_error, image_width, target_width)
    if not all(math.isfinite(v) for v in values) or min(marker_width, image_width, target_width) <= 0:
        return 0, 0
    distance_error = (target_width - marker_width) / target_width
    forward = min(MAX_FORWARD, max(0, 80 * (distance_error - 0.05)))
    horizontal = x_error * 1280 / image_width
    forward *= 1 - 0.35 * min(abs(horizontal) / 180, 1)
    turn = math.copysign(max(0, abs(horizontal) - 30) * 0.3, horizontal)
    turn = max(-MAX_TURN, min(MAX_TURN, turn))
    y = round(forward)
    # Integer rounding must preserve the receiver's no-pivot constraint.
    limit = math.floor(y * 0.75)
    x = max(-limit, min(limit, round(turn)))
    return (-x if invert_turn else x), y


def calibration_width(samples):
    if len(samples) < 30:
        raise ValueError('Need 30 valid marker measurements')
    if not all(math.isfinite(x) and x > 0 for x in samples):
        raise ValueError('Invalid marker measurement')
    center = statistics.median(samples)
    if max(samples) - min(samples) > center * 0.10:
        raise ValueError('Marker moved too much. Hold it still and press C again.')
    return center


def response(token, sample, target_width, now, preview=False, invert_turn=False):
    """Each response represents one unique captured frame, including no detection."""
    if sample is None or now - sample['captured_at'] > FRAME_MAX_AGE:
        return None
    found = sample['marker_width'] is not None and not preview
    x, y = (0, 0)
    if found:
        x, y = command(sample['marker_width'], sample['x_error'], sample['size'][0],
                       target_width, invert_turn)
    return f"CAM2 {token} {sample['frame_id']} {int(found)} {x} {y}\n"
