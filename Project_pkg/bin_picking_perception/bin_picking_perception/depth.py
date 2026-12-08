"""Depth image decoding and a fixed metric colour scale for display (no GUI dependencies)."""
import struct
import zlib

import numpy as np


def decode_depth(message):
    """Decode a sensor_msgs/Image depth message to an H x W float32 array of optical Z in metres.

    Supports 16UC1 (millimetres) and 32FC1 (metres) with any endianness and row stride;
    zero, negative and non-finite values become NaN.
    """
    formats = {'16UC1': ('u2', .001), '32FC1': ('f4', 1.)}
    if message.encoding not in formats:
        raise ValueError(f'Expected 16UC1 (mm) or 32FC1 (m), got {message.encoding}')
    kind, scale = formats[message.encoding]
    dtype = np.dtype(('>' if message.is_bigendian else '<') + kind)
    if message.width <= 0 or message.height <= 0:
        raise ValueError('Image dimensions must be positive')
    if message.step < message.width * dtype.itemsize:
        raise ValueError('Image row stride is too short')
    data = bytes(message.data)
    if len(data) != message.step * message.height:
        raise ValueError('Image data length does not match height * step')
    values = np.ndarray((message.height, message.width), dtype=dtype, buffer=data,
                        strides=(message.step, dtype.itemsize)).astype(np.float32) * scale
    values[~np.isfinite(values) | (values <= 0)] = np.nan
    return values


# Colour profiles for depth display. 'Normal': one ramp over the whole display range (near red,
# far blue). period (metres): the ramp repeats every period, so a few millimetres change the
# colour visibly, but one colour then stands for several depths one period apart.
# window (above, below; metres): one ramp over the short range from `above` nearer than the
# reference depth to `below` farther (see reference_depth); anything outside is clipped to
# red / blue.
COLOUR_PROFILES = (dict(name='Normal'), dict(name='Contrast (5 cm)', period=.05),
                   dict(name='High contrast', window=(.10, .03)))
RAMP = np.array([[255, 50, 30], [255, 220, 0], [0, 220, 170], [25, 65, 255]])
# The repeating ramp closes on itself (through magenta back to red), so there is no hard edge
# where a period ends.
CYCLE = np.array([*RAMP, [200, 40, 220], RAMP[0]])


def reference_depth(depth):
    """Reference depth of the window profile: median of the valid depths in the central third of the image.

    Returns None with fewer than 50 valid pixels there (in a tiny image, fewer than half).
    """
    height, width = depth.shape[:2]
    middle = depth[height // 3:max(height // 3 + 1, 2 * height // 3), width // 3:max(width // 3 + 1, 2 * width // 3)]
    values = middle[np.isfinite(middle) & (middle > 0)]
    return float(np.median(values)) if len(values) >= min(50, max(1, middle.size // 2)) else None


def window_range(reference, window, previous=None, step=.004):
    """(near, far) range of a window profile (above, below) around the reference depth (metres).

    The previous range is kept while the reference moved less than step from the one it was
    made for, so the colours do not flicker with the noise.
    """
    above, below = window
    if previous is not None and abs(previous[1] - below - reference) < step:
        return previous
    return max(reference - above, 1e-3), reference + below


def colourize(depth, near, far, period=None):
    """Colourise depth (metres) with a fixed scale: near is red, far is blue, invalid pixels black.

    period (metres): the colours repeat every period starting at near; None: one ramp from near
    to far. Returns an H x W x 3 uint8 image; never auto-normalises.
    """
    if not np.isfinite([near, far]).all() or not 0 <= near < far:
        raise ValueError('Require 0 <= min_depth < max_depth, in metres')
    valid = np.isfinite(depth) & (depth > 0)
    if period is None:
        level, stops = np.clip((np.where(valid, depth, near) - near) / (far - near), 0, 1), RAMP
    elif np.isfinite(period) and period > 0:
        level, stops = ((np.where(valid, depth, near) - near) / period) % 1., CYCLE
    else:
        raise ValueError('The colour period must be positive, in metres')
    result = np.stack([np.interp(level, np.linspace(0, 1, len(stops)), stops[:, c])
                       for c in range(3)], axis=-1).astype(np.uint8)
    result[~valid] = 0
    return result


def png_bytes(rgb):
    """Encode an H x W x 3 uint8 RGB image as PNG bytes using only the standard library."""
    height, width, channels = rgb.shape
    if channels != 3 or rgb.dtype != np.uint8:
        raise ValueError('Expected RGB8')

    def chunk(name, data):
        return (struct.pack('!I', len(data)) + name + data +
                struct.pack('!I', zlib.crc32(name + data) & 0xffffffff))

    rows = b''.join(b'\0' + row.tobytes() for row in rgb)
    return (b'\x89PNG\r\n\x1a\n' +
            chunk(b'IHDR', struct.pack('!2I5B', width, height, 8, 2, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(rows, 1)) + chunk(b'IEND', b''))
