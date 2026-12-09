"""Direction-change log for the hardware team (turn_log.py, used by nav_logger)."""
import unittest
from math import pi, radians

from leo_task_scheduler.turn_log import CSV_HEADER, TurnLog


class TurnLogTests(unittest.TestCase):
    def test_new_goal_prints_current_and_target(self):
        log = TurnLog()
        (event,) = log.set_target(0.0, (3.0, 4.0, pi / 2), (0.0, 0.0, 0.0))
        self.assertEqual(event.kind, 'goal')
        self.assertAlmostEqual(event.distance, 5.0)
        self.assertIn('current (0.00, 0.00, 0 deg)', event.text())
        self.assertIn('target (3.00, 4.00, 90 deg) dist 5.00 m', event.text())
        self.assertEqual(len(event.csv_row()), len(CSV_HEADER))

    def test_same_goal_republished_by_the_planner_is_not_repeated(self):
        log = TurnLog()
        log.set_target(0.0, (3.0, 4.0, 0.0), (0, 0, 0))
        self.assertEqual(log.set_target(1.0, (3.01, 4.0, 0.0), (0.5, 0, 0)), [])

    def test_turn_logged_once_per_threshold(self):
        log = TurnLog(turn_threshold_deg=30)
        log.set_target(0.0, (0.0, 2.0, 0.0), (0.0, 0.0, 0.0))
        events = []
        for k in range(10):                       # turn on the spot to 90 deg
            events += log.update(0.1 * k, 0.0, 0.0, radians(10 * k))
        turns = [e for e in events if e.kind == 'turn']
        self.assertEqual(len(turns), 3)           # at 30, 60, 90 deg
        self.assertAlmostEqual(turns[0].turned_deg, 30.0)
        self.assertEqual(turns[-1].target, (0.0, 2.0, 0.0))
        self.assertAlmostEqual(turns[-1].bearing_deg, 0.0)   # now facing the target

    def test_turn_across_plus_minus_180(self):
        log = TurnLog(turn_threshold_deg=30)
        log.update(0.0, 0, 0, radians(170))
        (event,) = log.update(0.1, 0, 0, radians(-160))   # +30 deg through 180
        self.assertAlmostEqual(event.turned_deg, 30.0)

    def test_status_column_and_state_events(self):
        log = TurnLog()
        log.update(0.0, 0.0, 0.0, 0.0)
        (e,) = log.set_status(0.1, 'SEARCHING', False, '')
        self.assertEqual((e.kind, e.status), ('state', 'exploring'))
        self.assertEqual(log.set_status(0.2, 'SEARCHING', False, ''), [])   # no change
        (e,) = log.set_status(0.3, 'NAVIGATING_TO_OBJECT', False, 'hue_014_1')
        self.assertEqual((e.status, e.block), ('going_to_block', 'hue_014_1'))
        log.set_status(0.4, 'NAVIGATING_TO_BIN', True, 'hue_014_1')
        (g,) = log.set_target(0.5, (-0.6, 0.0, 3.1), (1.0, 0.0, 0.0))
        row = dict(zip(CSV_HEADER, g.csv_row()))
        self.assertEqual((row['status'], row['carrying'], row['block']),
                         ('carrying_to_bin', 'yes', 'hue_014_1'))
        self.assertIn('[carrying_to_bin, carrying hue_014_1]', g.text())

    def test_straight_driving_is_not_a_turn_and_stop_is_logged(self):
        log = TurnLog(still_time=0.5)
        events = []
        for k in range(10):
            events += log.update(0.1 * k, 0.05 * k, 0.0, 0.0)   # 0.5 m/s straight
        self.assertEqual(events, [])
        for k in range(10, 20):
            events += log.update(0.1 * k, 0.45, 0.0, 0.0)       # stopped
        self.assertEqual([e.kind for e in events], ['stop'])
        self.assertAlmostEqual(events[0].x, 0.45)


if __name__ == '__main__':
    unittest.main()
