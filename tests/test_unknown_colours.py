"""Block and bin colours are not known in advance (colour.py, tracking.py)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(__file__))  # test_explore_lite, explore_lite_model

from leo_task_scheduler.colour import ColourFeature, HueClassifier
from leo_task_scheduler.tracking import DetectionTracker


def feature(*samples):
    f = ColourFeature()
    for s in samples:
        f.add(*s)
    return f


class ColourFeatureTests(unittest.TestCase):
    def test_hue_distance_is_circular(self):
        red_low, red_high = feature((2, 200, 200)), feature((178, 200, 200))
        self.assertAlmostEqual(red_low.distance(red_high), 4 / 90)

    def test_achromatic_and_chromatic_are_far_apart(self):
        white, grey = feature((0, 10, 240)), feature((90, 20, 150))
        self.assertLess(white.distance(grey), 0.2)                 # both achromatic
        self.assertEqual(white.distance(feature((60, 200, 200))), 1.0)

    def test_dark_but_saturated_sample_is_black_not_a_hue(self):
        # OpenCV saturation is often high for dark pixels: the hue is noise there.
        # HueClassifier calls v < 50 'black', so the colour average must agree, or a
        # black block (s 60, v 30) and its black bin (s 50, v 40) never match.
        block, bin_ = feature((171, 60, 30)), feature((171, 50, 40))
        self.assertFalse(block.chromatic)
        self.assertLess(block.distance(bin_), 0.1)
        self.assertEqual(block.distance(feature((29, 122, 162))), 1.0)   # not the yellow bin


class BinMatchingTests(unittest.TestCase):
    def see(self, tr, cl, kind, hsv, x, y, n=3):
        for k in range(n):
            tr.add(kind, cl.classify(*hsv), x, y, float(k), hsv=hsv)

    def test_block_and_bin_in_different_hue_classes_are_matched(self):
        # Matte bin under other light: hue 14 apart (> tolerance 10) -> different labels.
        tr, cl = DetectionTracker(min_hits=2), HueClassifier()
        self.see(tr, cl, 'block', (100, 200, 200), 3.0, 0.0)
        self.see(tr, cl, 'block', (20, 200, 200), 3.0, 2.0)
        self.see(tr, cl, 'block', (160, 200, 200), 3.0, 4.0)
        self.see(tr, cl, 'bin', (114, 120, 120), -0.6, 0.8)
        self.see(tr, cl, 'bin', (34, 120, 120), -0.6, 0.0)
        self.see(tr, cl, 'bin', (172, 120, 120), -0.6, -0.8)
        tr.update_aliases()
        targets = {key: (a.x, a.y) for key, a in tr.aliases.items()}
        self.assertEqual(targets, {'hue_100_1': (-0.6, 0.8), 'hue_020_1': (-0.6, 0.0),
                                   'hue_160_1': (-0.6, -0.8)})
        due = [t for t in tr.due_reports(10.0) if t.kind == 'bin']
        self.assertIn('hue_100_1', [t.color for t in due])         # sent under block key

    def test_white_block_matches_grey_looking_bin(self):
        tr, cl = DetectionTracker(min_hits=2), HueClassifier()
        self.see(tr, cl, 'block', (0, 10, 240), 3.0, 0.0)           # white
        self.see(tr, cl, 'bin', (0, 15, 150), -0.6, 0.0)            # dimmer: "grey"
        tr.update_aliases()
        self.assertEqual(tr.aliases, {})          # not sure yet with one bin seen: wait
        self.see(tr, cl, 'bin', (60, 200, 200), -0.6, 0.8)
        self.see(tr, cl, 'bin', (120, 200, 200), -0.6, -0.8)
        tr.update_aliases()                       # all three bins: one-to-one match
        self.assertEqual(tr.bins['bin_1'].color, 'grey')
        self.assertEqual(tr.aliases['white_1'].alias_of, 'bin_1')

    def test_unclear_match_waits_until_all_bins_are_seen(self):
        tr, cl = DetectionTracker(min_hits=2, alias_max_distance=0.25), HueClassifier()
        self.see(tr, cl, 'block', (100, 200, 200), 3.0, 0.0)
        self.see(tr, cl, 'bin', (40, 200, 200), -0.6, 0.0)          # 60 units away
        tr.update_aliases()
        self.assertEqual(tr.aliases, {})

    def test_same_label_bin_is_used(self):
        tr, cl = DetectionTracker(min_hits=2), HueClassifier()
        self.see(tr, cl, 'block', (100, 200, 200), 3.0, 0.0)
        self.see(tr, cl, 'bin', (103, 150, 150), -0.6, 0.0)
        tr.update_aliases()
        self.assertEqual(tr.aliases['hue_100_1'].alias_of, 'bin_1')

    def test_two_bins_with_the_same_label_stay_apart(self):
        # Orange and yellow can fall into one hue class; their positions keep them apart
        # and the colour average decides which block goes where.
        tr, cl = DetectionTracker(min_hits=2), HueClassifier(hue_tolerance=10)
        self.see(tr, cl, 'bin', (21, 200, 200), -0.6, 0.0)
        self.see(tr, cl, 'bin', (13, 200, 200), -0.6, 0.8)        # same class as 21
        self.see(tr, cl, 'bin', (120, 200, 200), -0.6, -0.8)
        self.see(tr, cl, 'block', (13, 200, 200), 3.0, 0.0)
        self.see(tr, cl, 'block', (27, 200, 200), 3.0, 2.0)
        self.see(tr, cl, 'block', (120, 200, 200), 3.0, 4.0)
        self.assertEqual(len(tr.bins), 3)
        tr.update_aliases()
        where = {round(b.feature.hue): tr.aliases[b.ident].alias_of for b in tr.blocks}
        self.assertEqual(where, {13: 'bin_2', 27: 'bin_1', 120: 'bin_3'})

    def test_flickering_label_stays_one_block(self):
        tr = DetectionTracker(min_hits=2)
        for k, label in enumerate(['white', 'grey', 'white', 'white']):
            tr.add('block', label, 3.0 + 0.01 * k, 0.0, float(k))
        self.assertEqual(len(tr.blocks), 1)
        self.assertEqual(tr.blocks[0].color, 'white')               # majority


class UnknownColourMissionTests(unittest.TestCase):
    """Whole offline mission (explore_lite model) with colours nobody chose in advance."""

    def run_with(self, block_hsv, bin_hsv):
        from test_explore_lite import run_mission
        from leo_task_scheduler.mock_world_model import World
        world = World()
        blocks = [t for t in world.things if t.kind == 'block']
        bins = [t for t in world.things if t.kind == 'bin']
        for k, (b, hsv) in enumerate(zip(blocks, block_hsv)):
            b.hsv, b.color = hsv, 'c%d' % k
        for k, (b, hsv) in enumerate(zip(bins, bin_hsv)):   # bins in another order
            b.hsv, b.color = hsv[1], 'c%d' % hsv[0]
        s, _, _, _ = run_mission(world)
        self.assertEqual((s.state, s.outcome), ('COMPLETED', 'all_delivered'), s.snapshot())

    def test_white_red_green_with_matte_bins(self):
        # Bins: hue shifted by up to 9, less saturated and darker; the white bin looks grey.
        self.run_with([(0, 10, 240), (178, 220, 200), (60, 200, 180)],
                      [(2, (69, 130, 120)), (0, (0, 20, 160)), (1, (7, 150, 140))])

    def test_close_hues_blue_and_violet(self):
        self.run_with([(110, 220, 200), (130, 220, 200), (25, 220, 220)],
                      [(1, (138, 140, 140)), (2, (30, 150, 160)), (0, (104, 140, 140))])


if __name__ == '__main__':
    unittest.main()
