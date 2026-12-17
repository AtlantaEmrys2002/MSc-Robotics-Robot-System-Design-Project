"""Shared ROS helpers for the test nodes: robot pose from TF, result files, printing."""
import csv
import json
import math
import os
import subprocess
import time

from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .checks import FAIL, PASS, WARN

COLOUR = {PASS: '\033[32m', WARN: '\033[33m', FAIL: '\033[31m'}
RESET = '\033[0m'


def yaw_of(q):
    """Heading (rad) of a geometry_msgs quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseSource:
    """Robot pose (x, y, yaw) in `frame` from TF."""

    def __init__(self, node, frame='map', base_frame='base_footprint'):
        self.frame, self.base_frame = frame, base_frame
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def get(self):
        """Current pose, or None if the transform is not available."""
        try:
            t = self.buffer.lookup_transform(self.frame, self.base_frame, Time())
        except TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)


def git_commit():
    """Short commit of the checkout this package was built from, or ''."""
    here = os.path.dirname(os.path.realpath(__file__))
    try:
        return subprocess.run(['git', '-C', here, 'rev-parse', '--short', 'HEAD'],
                              capture_output=True, text=True, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ''


def results_dir(path):
    """Create and return the results folder (default ~/nav_test_results)."""
    path = os.path.expanduser(path)
    os.makedirs(path, exist_ok=True)
    return path


def save(directory, test, summary, rows=None, header=None):
    """Write <test>_<time>.json (summary) and, with rows, <test>_<time>.csv. Returns the
    JSON path."""
    stamp = time.strftime('%Y%m%d_%H%M%S')
    base = os.path.join(results_dir(directory), '%s_%s' % (test, stamp))
    summary = dict(summary, test=test, time=stamp, git_commit=git_commit())
    with open(base + '.json', 'w') as f:
        json.dump(summary, f, indent=2)
    if rows is not None:
        with open(base + '.csv', 'w', newline='') as f:
            writer = csv.writer(f)
            if header:
                writer.writerow(header)
            writer.writerows(rows)
    return base + '.json'


def line(status, text):
    """Print one coloured result line."""
    print('%s[%s]%s %s' % (COLOUR.get(status, ''), status, RESET, text), flush=True)


def confirm(question, assume_yes):
    """Ask before the robot moves (skipped with --yes)."""
    if assume_yes:
        return True
    try:
        return input(question + ' [y/N] ').strip().lower() in ('y', 'yes')
    except EOFError:
        return False


def spin_for(executor, seconds):
    """Spin the executor for a while."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)


def wait_until(executor, condition, timeout):
    """Spin until condition() is true or timeout seconds pass; returns condition()."""
    end = time.monotonic() + timeout
    while not condition() and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.1)
    return condition()
