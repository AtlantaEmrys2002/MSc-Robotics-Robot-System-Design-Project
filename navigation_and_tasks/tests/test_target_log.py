"""Offline tests of target_log.py (no ROS): table, CSV rows, status and drift."""
import math
import unittest

from leo_task_scheduler.target_log import CSV_HEADER, TargetLog, kind_of, map_to_world


class TargetLogTest(unittest.TestCase):
    def setUp(self):
        self.log = TargetLog(history_length=3, move_epsilon_m=0.01)

    def test_kind(self):
        self.assertEqual(kind_of('bin:block_1', ''), 'bin')
        self.assertEqual(kind_of('x', 'Bin'), 'bin')
        self.assertEqual(kind_of('block_1', 'Cube'), 'block')

    def test_new_same_moved(self):
        event, e = self.log.update(0.0, 'block_1', 'block_1', 'Cube', (2.0, 1.0), (1.7, 1.0, 0.0))
        self.assertEqual((event, e.kind, e.status, e.updates), ('new', 'block', 'queued', 1))
        event, _ = self.log.update(3.0, 'block_1', 'block_1', 'Cube', (2.005, 1.0),
                                   (1.7, 1.0, 0.0))
        self.assertEqual(event, 'same')
        event, e = self.log.update(6.0, 'block_1', 'block_1', 'Cube', (2.1, 1.0),
                                   (1.8, 1.0, 0.0))
        self.assertEqual(event, 'moved')
        self.assertAlmostEqual(e.shift_from_first, 0.1, places=6)
        self.assertEqual(e.updates, 3)

    def test_history_is_bounded(self):
        for i in range(10):
            self.log.update(i, 'b', 'b', 'Cube', (i * 0.1, 0.0), (0.0, 0.0, 0.0))
        self.assertEqual(len(self.log.entries['b'].history), 3)
        self.assertAlmostEqual(self.log.entries['b'].history[-1][0], 0.9)

    def test_status_and_bin_match(self):
        self.log.update(0, 'block_1', 'block_1', 'Cube', (2, 1), (1.7, 1, 0))
        self.log.update(0, 'block_2', 'block_2', 'Sphere', (3, 1), (2.7, 1, 0))
        self.log.update(0, 'bin:block_1', 'block_1', 'Bin', (0, 0), (0.4, 0, math.pi))
        changed = self.log.set_status({'active_object': 'block_1', 'queued': ['block_2'],
                                       'completed': []})
        self.assertEqual([e.object_id for e in changed], ['block_1'])
        self.assertEqual(self.log.entries['block_1'].status, 'active')
        self.assertEqual(self.log.entries['bin:block_1'].status, 'bin')
        self.assertIs(self.log.bin_for(self.log.entries['block_1']),
                      self.log.entries['bin:block_1'])
        self.assertIsNone(self.log.bin_for(self.log.entries['block_2']))
        self.log.set_status({'active_object': None, 'completed': ['block_1']})
        self.assertEqual(self.log.entries['block_1'].status, 'completed')

    def test_csv_row_and_table(self):
        _, e = self.log.update(1.0, 'block_1', 'block_1', 'Cube', (2, 1), (1.7, 1, 0))
        row = self.log.csv_row(2.0, 'new', e, (0.0, 1.0, 0.0), 'exploring')
        self.assertEqual(len(row), len(CSV_HEADER))
        self.assertEqual(row[CSV_HEADER.index('robot_to_approach_m')], '1.700')
        row = self.log.csv_row(2.0, 'new', e, None, None)
        self.assertEqual(row[CSV_HEADER.index('robot_x')], '')
        text = self.log.table(5.0, (0.0, 1.0, 0.0), 'exploring')
        self.assertIn('block_1', text)
        self.assertIn('( 2.00,  1.00)', text)
        self.assertIn('exploring', text)
        self.assertIn('no blocks', TargetLog().table(0.0))

    def test_colour_names_and_pairs(self):
        self.assertIsNone(self.log.set_colour('block_1', 'red'))       # before the target
        self.log.update(0, 'block_1', 'block_1', 'Cube', (2, 1), (1.7, 1, 0))
        self.assertEqual(self.log.entries['block_1'].colour_name, 'red')
        self.log.update(1, 'block_2', 'block_2', 'Cube', (3, 1), (2.7, 1, 0))
        self.log.update(2, 'bin:block_1', 'block_1', 'Bin', (0, 0), (0.4, 0, 0))
        self.log.update(2, 'bin:block_2', 'block_2', 'Bin', (0, 1), (0.4, 1, 0))
        self.log.set_colour('bin:block_1', 'red')
        self.log.set_colour('block_2', 'green')
        entry = self.log.set_colour('bin:block_2', 'blue')
        self.assertEqual(entry.object_id, 'bin:block_2')
        self.assertIsNone(self.log.set_colour('bin:block_2', 'blue'))   # unchanged
        verdicts = [(b.object_id, v) for b, _, v in self.log.pairs()]
        self.assertEqual(verdicts, [('block_1', 'ok'), ('block_2', 'MISMATCH')])
        text = self.log.table(3.0)
        self.assertIn('block_1 red block -> bin:block_1 red bin  [ok]', text)
        self.assertIn('[MISMATCH]', text)
        self.log.update(4, 'block_3', 'block_3', 'Cube', (5, 1), (4.7, 1, 0))
        self.assertEqual(self.log.pairs()[-1][2], 'no bin yet')

    def test_bin_seen_before_its_block(self):
        # Bins are shown as soon as they are seen (no block yet: empty colour key) ...
        self.log.update(0, 'bin_1', '', 'Bin', (0, 0), (0.4, 0, 0))
        self.log.set_colour('bin_1', 'red')
        self.assertEqual(self.log.entries['bin_1'].kind, 'bin')
        self.log.update(5, 'hue_002_1', 'hue_002_1', 'Cube', (3, 1), (2.7, 1, 0))
        self.log.set_colour('hue_002_1', 'red')
        self.assertEqual(self.log.pairs()[0][2], 'no bin yet')
        # ... then matched to the block (key filled in), and an early-style report with an
        # empty key does not undo the match.
        self.log.update(6, 'bin_1', 'hue_002_1', 'Bin', (0, 0), (0.4, 0, 0))
        self.log.update(9, 'bin_1', '', 'Bin', (0, 0), (0.4, 0, 0))
        self.assertEqual(self.log.pairs()[0][2], 'ok')
        self.assertEqual(len(self.log.entries), 2)

    def test_map_to_world(self):
        x, y, yaw = map_to_world(1.0, 0.0, 0.0, (2.0, 3.0, math.pi / 2))
        self.assertAlmostEqual(x, 2.0)
        self.assertAlmostEqual(y, 4.0)
        self.assertAlmostEqual(yaw, math.pi / 2)


if __name__ == '__main__':
    unittest.main()
