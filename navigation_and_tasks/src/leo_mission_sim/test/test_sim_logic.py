"""Offline tests of the simulation helpers (no ROS, no Gazebo).

Run: cd src/leo_mission_sim && python3 -m pytest test   (needs numpy, opencv, pyyaml)
"""
import math
import os
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from leo_mission_sim.arm_logic import ArmWorld
from types import SimpleNamespace

from leo_mission_sim.detect import find_objects, image_to_array, rgb_to_hsv
from leo_mission_sim.world_gen import block_rest_z, build_world, load_layout

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
LAYOUT = os.path.join(CONFIG, 'layout.yaml')
LAYOUTS = [os.path.join(CONFIG, f) for f in ('layout.yaml', 'layout_obstacles.yaml')]


def pinhole(width=640, height=480, hfov=1.396):
    """fx, fy, cx, cy of the simulated camera."""
    f = (width / 2) / math.tan(hfov / 2)
    return f, f, width / 2, height / 2


class WorldGenTests(unittest.TestCase):
    def test_world_has_every_object(self):
        for path in LAYOUTS:
            with self.subTest(path=path):
                self.check_world(load_layout(path))

    def check_world(self, layout):
        world = ET.fromstring(build_world(layout)).find('world')
        names = {m.get('name') for m in world.findall('model')}
        for colour in ('red', 'green', 'blue'):
            self.assertIn('block_' + colour, names)
            self.assertIn('bin_' + colour, names)
            self.assertIn('podium_' + colour, names)
        for side in 'nsew':
            self.assertIn('boundary_' + side, names)
        self.assertTrue(set(layout['obstacles']) <= names)
        plugins = {p.get('name') for p in world.findall('plugin')}
        self.assertIn('gz::sim::systems::UserCommands', plugins)   # needed by sim_arm
        self.assertIn('gz::sim::systems::Sensors', plugins)        # lidar + camera

    def test_layout_is_sane(self):
        for path in LAYOUTS:
            with self.subTest(path=path):
                self.check_layout(load_layout(path))

    def check_layout(self, layout):
        a = layout['arena']
        for group in ('blocks', 'bins'):
            for colour, (x, y) in layout[group].items():
                self.assertTrue(a['x_min'] < x < a['x_max'] and a['y_min'] < y < a['y_max'],
                                (group, colour))
        # bins next to the start (A6, C4): within 1.5 m of the origin
        for x, y in layout['bins'].values():
            self.assertLess(math.hypot(x, y), 1.5)
        # blocks level with the rover base (problem statement): about 0.1-0.3 m up
        self.assertTrue(0.1 < block_rest_z(layout) < 0.3)


class DetectorTests(unittest.TestCase):
    def scene(self, objects, size=(480, 640)):
        """Grey image, far background; objects = (rgb, (u0, v0, u1, v1), depth)."""
        rgb = np.full(size + (3,), 150, np.uint8)
        depth = np.full(size, np.inf, np.float32)
        for colour, (u0, v0, u1, v1), z in objects:
            rgb[v0:v1, u0:u1] = colour
            depth[v0:v1, u0:u1] = z
        return rgb, depth

    def test_block_and_bin_with_positions(self):
        fx, fy, cx, cy = pinhole()
        # red block 1.0 m ahead, centred: 0.05 m -> ~16 px; blue bin 1.5 m, 0.25 m wide
        bw = int(0.05 * fx / 1.0)
        binw = int(0.25 * fx / 1.5)
        rgb, depth = self.scene([
            ((220, 15, 15), (320 - bw // 2, 240 - bw // 2, 320 + bw // 2, 240 + bw // 2), 1.0),
            ((15, 40, 220), (100, 220, 100 + binw, 300), 1.5)])
        found = find_objects(rgb, depth, fx, fy, cx, cy)
        self.assertEqual([(f.colour, f.kind) for f in found], [('red', 'Cube'), ('blue', 'Bin')])
        red = found[0]
        self.assertAlmostEqual(red.xyz[2], 1.0, places=3)
        self.assertLess(abs(red.xyz[0]), 0.01)
        self.assertTrue(red.hsv[0] < 10 or red.hsv[0] > 170)
        blue = found[1]
        self.assertLess(blue.xyz[0], 0)            # left of the image centre = negative x
        self.assertTrue(100 <= blue.hsv[0] <= 130)

    def test_red_across_the_hue_wrap_has_a_red_mean(self):
        fx, fy, cx, cy = pinhole()
        rgb, depth = self.scene([((220, 15, 40), (300, 200, 330, 230), 1.0),    # hue ~176
                                 ((220, 40, 15), (330, 200, 340, 230), 1.0)])   # hue ~3
        found = find_objects(rgb, depth, fx, fy, cx, cy)
        self.assertEqual(len(found), 1)
        h = found[0].hsv[0]
        self.assertTrue(h < 10 or h > 170, h)      # not a meaningless ~90

    def test_object_cut_off_by_the_image_edge_is_ignored(self):
        """The visible strip of a bin at the image edge must not be reported as a Cube."""
        fx, fy, cx, cy = pinhole()
        rgb, depth = self.scene([((20, 200, 20), (0, 220, 20, 250), 0.8),        # left edge
                                 ((15, 40, 220), (625, 220, 640, 250), 0.8)])    # right edge
        self.assertEqual(find_objects(rgb, depth, fx, fy, cx, cy), [])

    def test_grey_and_far_objects_ignored(self):
        fx, fy, cx, cy = pinhole()
        rgb, depth = self.scene([((120, 120, 120), (300, 200, 340, 240), 1.0),   # grey
                                 ((20, 200, 20), (100, 100, 140, 140), 5.0)])    # too far
        self.assertEqual(find_objects(rgb, depth, fx, fy, cx, cy), [])


class ImageTests(unittest.TestCase):
    def test_hsv_matches_opencv(self):
        try:
            import cv2
        except ImportError:
            self.skipTest('OpenCV not installed')
        rng = np.random.default_rng(0)
        rgb = rng.integers(0, 256, (40, 50, 3), dtype=np.uint8)
        ours = rgb_to_hsv(rgb).astype(int)
        ref = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV).astype(int)
        dh = np.abs(ours[..., 0] - ref[..., 0])
        self.assertLessEqual(np.minimum(dh, 180 - dh).max(), 1)
        self.assertLessEqual(np.abs(ours[..., 1:] - ref[..., 1:]).max(), 1)

    def msg(self, array, encoding, pad=0):
        h, w = array.shape[:2]
        row = array.reshape(h, -1).view(np.uint8)
        data = np.zeros((h, row.shape[1] + pad), np.uint8)
        data[:, :row.shape[1]] = row
        return SimpleNamespace(height=h, width=w, step=data.shape[1], encoding=encoding,
                               is_bigendian=0, data=data.tobytes())

    def test_image_conversion_without_cv_bridge(self):
        rgb = np.arange(4 * 5 * 3, dtype=np.uint8).reshape(4, 5, 3)
        np.testing.assert_array_equal(image_to_array(self.msg(rgb, 'rgb8', pad=3)), rgb)
        np.testing.assert_array_equal(image_to_array(self.msg(rgb[..., ::-1].copy(), 'bgr8')),
                                      rgb)
        depth = np.linspace(0.2, 3.0, 20, dtype=np.float32).reshape(4, 5)
        np.testing.assert_allclose(image_to_array(self.msg(depth, '32FC1', pad=4)), depth)
        mm = (depth * 1000).astype(np.uint16)
        np.testing.assert_allclose(image_to_array(self.msg(mm, '16UC1')), mm / 1000.0,
                                   rtol=1e-6)


class ArmTests(unittest.TestCase):
    def world(self):
        return ArmWorld.from_layout(load_layout(LAYOUT))

    def test_pick_and_place_in_the_matching_bin(self):
        w = self.world()
        bx, by = w.blocks['block_red'].x, w.blocks['block_red'].y
        # robot 0.35 m west of the block, facing it: arm base 0.2 m from the block
        ok, holding, msg, obj = w.pick((bx - 0.35, by, 0.0))
        self.assertTrue(ok and holding, msg)
        self.assertEqual(obj.name, 'block_red')
        ok, holding, msg, _ = w.pick((bx - 0.35, by, 0.0))
        self.assertFalse(ok)                        # already holding
        rx, ry = w.bins['bin_red'].x, w.bins['bin_red'].y
        ok, holding, msg, pair = w.place((rx + 0.35, ry, math.pi))
        self.assertTrue(ok and not holding, msg)
        self.assertEqual(w.delivered, {'block_red': 'bin_red'})

    def test_out_of_reach_and_wrong_bin_fail(self):
        w = self.world()
        bx, by = w.blocks['block_green'].x, w.blocks['block_green'].y
        ok, holding, msg, _ = w.pick((bx - 1.0, by, 0.0))
        self.assertFalse(ok or holding, msg)
        self.assertTrue(w.pick((bx - 0.35, by, 0.0))[0])
        rx, ry = w.bins['bin_red'].x, w.bins['bin_red'].y
        ok, holding, msg, _ = w.place((rx + 0.35, ry, math.pi))
        self.assertFalse(ok)
        self.assertTrue(holding)
        self.assertIn('WRONG BIN', msg)


if __name__ == '__main__':
    unittest.main()
