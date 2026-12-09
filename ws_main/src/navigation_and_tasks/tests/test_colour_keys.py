"""ColourKeys: which key a block is reported under (colour name or similarity fallback)."""
import unittest

from leo_task_scheduler.colour_keys import ColourKeys
from leo_task_scheduler.tracking import DetectionTracker

HSV = {'red': (178, 200, 200), 'green': (60, 200, 200), 'blue': (120, 200, 200),
       'orange': (12, 200, 200)}


def tracker_with_bins(bins):
    """Tracker with confirmed bins: [(hsv name, x, y)] -> tracker, {hsv name: bin track}."""
    tr = DetectionTracker(min_hits=3, expected_bins=len(bins))
    out = {}
    for name, x, y in bins:
        for i in range(3):
            out[name] = tr.add('bin', name, x, y, float(i), hsv=HSV[name])
    return tr, out


def add_block(tr, name, x, y):
    for i in range(3):
        track = tr.add('block', name, x, y, float(i), hsv=HSV[name])
    return track


class BlockKeyTests(unittest.TestCase):
    def register_all(self, keys, tr):
        for name, track in keys.bins_to_register(tr):
            keys.accepted(name, track)

    def test_duplicate_blue_block_keeps_its_name(self):
        """Two tracks of one blue block: the one-to-one assignment gives one of them a
        far bin (red). Both must still go to the blue bin (was: MISMATCH blue -> red)."""
        tr, _ = tracker_with_bins([('red', 0, -1), ('green', 0, 0), ('blue', 0, 1)])
        keys = ColourKeys()
        self.register_all(keys, tr)
        first = add_block(tr, 'blue', 3.0, 1.0)
        second = add_block(tr, 'blue', 3.5, 1.0)     # duplicate track, 0.5 m away
        tr.update_aliases()
        alias_bins = {tr.aliases[b.ident].alias_of for b in (first, second)}
        self.assertEqual(len(alias_bins), 2)          # one of them got a non-blue bin
        self.assertEqual(keys.block_key(tr, first), 'blue')
        self.assertEqual(keys.block_key(tr, second), 'blue')

    def test_closer_similar_bin_still_wins(self):
        """An orange block named "red" goes to the orange bin, which is closer in colour
        than the bin registered as red."""
        tr, bins = tracker_with_bins([('red', 0, -1), ('orange', 0, 0), ('blue', 0, 1)])
        keys = ColourKeys(tolerance=25.0)
        self.register_all(keys, tr)
        block = add_block(tr, 'orange', 3.0, 0.0)
        tr.update_aliases()
        self.assertEqual(tr.aliases[block.ident].alias_of, bins['orange'].ident)
        self.assertEqual(keys.block_key(tr, block), block.ident)

    def test_key_is_fixed_after_first_call(self):
        tr, _ = tracker_with_bins([('red', 0, -1), ('green', 0, 0), ('blue', 0, 1)])
        keys = ColourKeys()
        self.register_all(keys, tr)
        block = add_block(tr, 'green', 3.0, 0.0)
        tr.update_aliases()
        self.assertEqual(keys.block_key(tr, block), 'green')
        tr.aliases.clear()
        self.assertEqual(keys.block_key(tr, block), 'green')


if __name__ == '__main__':
    unittest.main()
