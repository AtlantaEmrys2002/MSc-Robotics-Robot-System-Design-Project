"""Simple HSV colour detector for the simulation (numpy + OpenCV, no ROS).

SIMULATION ONLY: stands in for the team's perception (Millicent's detector) so that the
whole chain camera -> /perception/detections -> perception bridge -> scheduler can be run
in Gazebo. It finds red, green and blue regions in an RGB image, measures each region's
distance in the aligned depth image and returns, per object, its mean HSV (OpenCV ranges),
its 3D position in the camera optical frame (x right, y down, z forward) and whether it is a
block or a bin (by its size in metres).

Pure NumPy (no OpenCV, no cv_bridge): the apt builds of those are compiled against
NumPy 1.x and fail to import on machines where NumPy 2 was installed with pip.
"""
from collections import deque
from dataclasses import dataclass, field
from math import atan2, pi

import numpy as np


@dataclass
class DetectorConfig:
    """Thresholds (OpenCV HSV: h 0-180, s and v 0-255)."""

    hue_ranges: dict = field(default_factory=lambda: {
        'red': [(0, 10), (170, 180)], 'green': [(45, 80)], 'blue': [(100, 130)]})
    min_saturation: int = 100
    min_value: int = 50
    min_area_px: int = 30
    max_range_m: float = 3.0
    bin_min_size_m: float = 0.12   # larger than this (width or height) = bin
    block_type: str = 'Cube'
    bin_type: str = 'Bin'


@dataclass
class Found:
    """One detected object."""

    colour: str
    hsv: tuple          # (h, s, v), OpenCV ranges
    xyz: tuple          # camera optical frame [m]
    kind: str           # block_type or bin_type
    size_m: tuple       # (width, height) [m]
    area_px: int


def circular_mean_hue(hues):
    """Mean of OpenCV hues (0-180) on the circle: red near 0 and near 180 average correctly."""
    a = hues.astype(np.float64) * (2 * pi / 180.0)
    mean = atan2(float(np.sin(a).mean()), float(np.cos(a).mean())) % (2 * pi)
    return mean * 180.0 / (2 * pi)


def rgb_to_hsv(rgb):
    """RGB uint8 image -> HSV uint8 with OpenCV's ranges (h 0-179, s and v 0-255)."""
    f = rgb.astype(np.float32)
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    v = f.max(axis=2)
    delta = v - f.min(axis=2)
    s = np.where(v > 0, delta / np.maximum(v, 1e-6) * 255.0, 0.0)
    d = np.maximum(delta, 1e-6)
    h = np.where(v == r, (g - b) / d, np.where(v == g, 2.0 + (b - r) / d, 4.0 + (r - g) / d))
    h = np.where(delta > 0, (h * 60.0) % 360.0, 0.0) / 2.0
    out = np.stack([np.round(h) % 180, np.round(s), v], axis=2)
    return np.clip(out, 0, 255).astype(np.uint8)


def _shifted(mask, dy, dx):
    """mask shifted by (dy, dx), padded with False."""
    out = np.zeros_like(mask)
    h, w = mask.shape
    out[max(dy, 0):h + min(dy, 0), max(dx, 0):w + min(dx, 0)] = \
        mask[max(-dy, 0):h + min(-dy, 0), max(-dx, 0):w + min(-dx, 0)]
    return out


def open3x3(mask):
    """Morphological opening with a 3x3 square (removes single-pixel noise)."""
    offsets = [(dy, dx) for dy in (-1, 0, 1) for dx in (-1, 0, 1)]
    eroded = np.logical_and.reduce([_shifted(mask, dy, dx) for dy, dx in offsets])
    return np.logical_or.reduce([_shifted(eroded, dy, dx) for dy, dx in offsets])


def components(mask):
    """8-connected regions of a boolean mask: list of (rows, cols) index arrays."""
    seen = np.zeros(mask.shape, bool)
    h, w = mask.shape
    regions = []
    for y0, x0 in zip(*np.nonzero(mask)):
        if seen[y0, x0]:
            continue
        seen[y0, x0] = True
        queue, rows, cols = deque([(y0, x0)]), [], []
        while queue:
            y, x = queue.popleft()
            rows.append(y)
            cols.append(x)
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        queue.append((ny, nx))
        regions.append((np.array(rows), np.array(cols)))
    return regions


def find_objects(rgb, depth, fx, fy, cx, cy, cfg=None):
    """Detect coloured objects.

    @param rgb    HxWx3 uint8 image, RGB order.
    @param depth  HxW float depth image [m] aligned with rgb (inf / nan / 0 = no depth).
    @param fx, fy, cx, cy  Pinhole intrinsics (from CameraInfo K).
    @return list of Found, nearest first.
    """
    cfg = cfg or DetectorConfig()
    hsv = rgb_to_hsv(rgb)
    hue, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    coloured = (sat >= cfg.min_saturation) & (val >= cfg.min_value)
    valid_depth = np.isfinite(depth) & (depth > 0.05) & (depth < cfg.max_range_m)
    found = []
    for colour, ranges in cfg.hue_ranges.items():
        mask = np.zeros(hue.shape, bool)
        for lo, hi in ranges:
            mask |= (hue >= lo) & (hue <= min(hi, 179))
        mask = open3x3(mask & coloured)
        for rows, cols in components(mask):
            area = len(rows)
            if area < cfg.min_area_px:
                continue
            if cols.min() == 0 or cols.max() == mask.shape[1] - 1:
                # Cut off by the left / right image edge: size and centre are wrong (the
                # visible strip of a bin looks like a "Cube"). Wait until it is in view.
                continue
            good = valid_depth[rows, cols]
            if good.sum() < max(5, area // 5):
                continue   # no reliable depth (too far or out of range)
            z = float(np.median(depth[rows, cols][good]))
            u, v = float(cols.mean()), float(rows.mean())
            x = (u - cx) * z / fx
            y = (v - cy) * z / fy
            w_m = (cols.max() - cols.min() + 1) * z / fx
            h_m = (rows.max() - rows.min() + 1) * z / fy
            kind = cfg.bin_type if max(w_m, h_m) > cfg.bin_min_size_m else cfg.block_type
            region = hsv[rows, cols]
            mean_hsv = (circular_mean_hue(region[:, 0]), float(region[:, 1].mean()),
                        float(region[:, 2].mean()))
            found.append(Found(colour, mean_hsv, (x, y, z), kind, (w_m, h_m), area))
    found.sort(key=lambda f: f.xyz[2])
    return found


def image_to_array(msg):
    """sensor_msgs/Image -> numpy array, without cv_bridge.

    cv_bridge from apt is built against NumPy 1.x and fails to import when NumPy 2 is
    installed with pip; this conversion works with either. Supports rgb8 / bgr8 (returned
    as RGB, HxWx3 uint8) and 32FC1 / 16UC1 depth (returned in metres, HxW float32).
    """
    h, w, step = msg.height, msg.width, msg.step
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc in ('rgb8', 'bgr8'):
        img = data.reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        return np.ascontiguousarray(img[:, :, ::-1] if enc == 'bgr8' else img)
    if enc == '32fc1':
        dtype, scale = np.dtype('<f4') if not msg.is_bigendian else np.dtype('>f4'), 1.0
    elif enc == '16uc1':
        dtype, scale = np.dtype('<u2') if not msg.is_bigendian else np.dtype('>u2'), 0.001
    else:
        raise ValueError('unsupported image encoding ' + msg.encoding)
    rows = data.reshape(h, step)[:, :w * dtype.itemsize]
    return np.ascontiguousarray(rows).view(dtype).reshape(h, w).astype(np.float32) * scale
