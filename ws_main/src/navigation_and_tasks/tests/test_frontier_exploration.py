"""Frontier extraction and explorer decision logic (ported from PR #1, extended)."""
import unittest

from leo_task_scheduler.frontier_exploration import Grid, FrontierExplorer
from leo_task_scheduler.exploration import ExplorerLogic


def make_grid(rows, resolution=1.0, origin=(0, 0), yaw=0.0):
    return Grid(len(rows[0]), len(rows), resolution, origin[0], origin[1],
                tuple(value for row in rows for value in row), yaw)


class FrontierTests(unittest.TestCase):
    def setUp(self):
        self.explorer = FrontierExplorer(robot_radius_m=0,
                                         min_frontier_cells=1)

    def test_unknown_adjacent_to_reachable_free(self):
        grid = make_grid([
            [100, 100, 100, 100, 100],
            [100, 0, 0, -1, -1],
            [100, 0, 0, -1, -1],
            [100, 100, 100, 100, 100],
        ])
        goal = self.explorer.choose(grid, 1.5, 1.5)
        self.assertIsNotNone(goal)
        self.assertEqual(goal.x, 2.5)
        self.assertIn(goal.y, (1.5, 2.5))

    def test_no_frontier_on_fully_known_map(self):
        grid = make_grid([[0, 0], [0, 0]])
        self.assertIsNone(self.explorer.choose(grid, 0.5, 0.5))

    def test_disconnected_frontier_is_not_selected(self):
        grid = make_grid([
            [0, 0, 100, 0, -1],
            [0, 0, 100, 0, -1],
        ])
        self.assertIsNone(self.explorer.choose(grid, 0.5, 0.5))

    def test_blacklist_prevents_repeat(self):
        grid = make_grid([[0, 0, -1], [0, 0, -1]])
        first = self.explorer.choose(grid, 0.5, 0.5)
        self.assertIsNotNone(first)
        self.explorer.blacklist_goal(first.x, first.y, radius_m=2)
        self.assertIsNone(self.explorer.choose(grid, 0.5, 0.5))

    def test_occupied_robot_cell_rejected(self):
        self.assertIsNone(self.explorer.choose(make_grid([[100, -1]]), 0.5, 0.5))

    def test_rotated_map_coordinates(self):
        from math import pi
        grid = make_grid([[0, -1]], origin=(4, 5), yaw=pi / 2)
        self.assertEqual(grid.cell(3.5, 5.5), (0, 0))
        x, y = grid.world(0, 0)
        self.assertAlmostEqual(x, 3.5)
        self.assertAlmostEqual(y, 5.5)

    def test_invalid_grid_rejected(self):
        with self.assertRaises(ValueError):
            Grid(2, 2, 1.0, 0, 0, (0, 0, 0))

    def test_bounds_exclude_frontiers_outside_arena(self):
        grid = make_grid([[-1, 0, 0, 0, -1]])
        explorer = FrontierExplorer(robot_radius_m=0, min_frontier_cells=1,
                                    bounds=[2.0, 10.0, -10.0, 10.0])
        goal = explorer.choose(grid, 2.5, 0.5)
        self.assertEqual((goal.x, goal.y), (3.5, 0.5))   # the x < 2 frontier is ignored
        with self.assertRaises(ValueError):
            FrontierExplorer(bounds=[1.0, 0.0, 0.0, 1.0])

    def test_robot_close_to_wall_still_finds_frontier(self):
        # Robot centre 0.15 m from a wall, i.e. inside the 0.25 m inflation.
        rows = [[100] * 20] + [[0] * 19 + [-1] for _ in range(6)]
        grid = make_grid(rows, resolution=0.1)
        explorer = FrontierExplorer(robot_radius_m=0.25, min_frontier_cells=1)
        self.assertIsNotNone(explorer.choose(grid, 0.55, 0.25))
        self.assertEqual(explorer.last_reason, '')

    def test_robot_in_unknown_cell_is_not_reported_as_explored(self):
        explorer = FrontierExplorer(robot_radius_m=0, min_frontier_cells=1)
        self.assertIsNone(explorer.choose(make_grid([[-1, 0]]), 0.5, 0.5))
        self.assertEqual(explorer.last_reason, 'robot_not_free')
        logic = ExplorerLogic(explorer, empty_maps_required=1)
        logic.resume()
        self.assertIsNone(logic.step(make_grid([[-1, 0]]), 1, 0.5, 0.5))
        self.assertFalse(logic.done)

    def test_inflation_blocks_narrow_passage(self):
        # Open room (x < 1 m) leading into a 0.1 m wide corridor that ends in unknown space.
        room = [0] * 10
        rows = [[0] * 10 + [100] * 9 + [100] for _ in range(4)]
        rows += [room + [0] * 9 + [-1]]
        rows += [[0] * 10 + [100] * 9 + [100] for _ in range(4)]
        grid = make_grid(rows, resolution=0.1)
        self.assertIsNotNone(FrontierExplorer(robot_radius_m=0.0, min_frontier_cells=1)
                             .choose(grid, 0.25, 0.45))
        tight = FrontierExplorer(robot_radius_m=0.25, min_frontier_cells=1)
        self.assertIsNone(tight.choose(grid, 0.25, 0.45))
        self.assertEqual(tight.last_reason, 'no_frontier')


OPEN = [[0, 0, -1], [0, 0, -1]]
CLOSED = [[0, 0, 0], [0, 0, 0]]


class ExplorerLogicTests(unittest.TestCase):
    def setUp(self):
        self.logic = ExplorerLogic(FrontierExplorer(robot_radius_m=0, min_frontier_cells=1),
                                   empty_maps_required=2, max_failures=2)

    def step(self, rows, map_id=1):
        return self.logic.step(make_grid(rows), map_id, 0.5, 0.5)

    def test_idle_until_resumed(self):
        self.assertIsNone(self.step(OPEN))
        self.logic.resume()
        kind, goal = self.step(OPEN)
        self.assertEqual(kind, 'goal')
        self.assertIsNone(self.step(OPEN))  # one goal at a time

    def test_pause_returns_goal_to_cancel_and_ignores_its_result(self):
        self.logic.resume()
        self.step(OPEN)
        self.assertIsNotNone(self.logic.pause())
        self.assertIsNone(self.logic.goal_finished(False))
        self.assertEqual(self.logic.failures, 0)
        self.assertIsNone(self.step(OPEN))

    def test_single_empty_map_is_not_proof_of_done(self):
        self.logic.resume()
        self.assertIsNone(self.step(CLOSED, map_id=1))
        self.assertIsNone(self.step(CLOSED, map_id=1))  # same map again: still not done
        self.assertEqual(self.step(CLOSED, map_id=2), ('done', 'no reachable frontier left'))
        self.assertTrue(self.logic.done)
        self.assertFalse(self.logic.resume())  # never explores again

    def test_new_frontier_resets_empty_count(self):
        self.logic.resume()
        self.step(CLOSED, map_id=1)
        self.assertEqual(self.step(OPEN, map_id=2)[0], 'goal')
        self.logic.goal_finished(True)
        self.assertIsNone(self.step(CLOSED, map_id=3))

    def test_repeated_unreachable_goals_end_search(self):
        self.logic.resume()
        self.step(OPEN)
        self.assertIsNone(self.logic.goal_finished(False))
        grid = make_grid([[0, 0, -1, 0, -1], [0, 0, -1, 0, -1]])
        self.logic.explorer.blacklist.clear()
        self.logic.step(grid, 2, 0.5, 0.5)
        self.assertEqual(self.logic.goal_finished(False)[0], 'done')

    def test_reached_frontier_that_stays_is_not_revisited(self):
        self.logic.resume()
        kind, goal = self.step(OPEN)
        self.logic.goal_finished(True)
        self.assertIsNone(self.step(OPEN))           # same frontier again -> blacklisted
        self.assertEqual(len(self.logic.explorer.blacklist), 1)



class RepeatSearchTests(unittest.TestCase):
    def test_new_pass_forgets_coverage_and_blacklist(self):
        from leo_task_scheduler.coverage import CameraCoverage
        coverage = CameraCoverage(range_m=3.0, fov_deg=360.0, robot_radius_m=0.0)
        explorer = FrontierExplorer(robot_radius_m=0, min_frontier_cells=1)
        logic = ExplorerLogic(explorer, empty_maps_required=1, coverage=coverage,
                              repeat_search=True)
        logic.resume()
        grid = make_grid(CLOSED)
        logic.observe(grid, 0.5, 0.5, 0.0)
        explorer.blacklist_goal(5.0, 5.0, 0.5)
        result = logic.step(grid, 1, 0.5, 0.5)
        self.assertEqual(result[0], 'restart')
        self.assertEqual(logic.passes, 2)
        self.assertTrue(logic.running)
        self.assertFalse(logic.done)
        self.assertEqual(coverage.covered, set())
        self.assertEqual(explorer.blacklist, [])

    def test_repeated_failures_also_restart(self):
        logic = ExplorerLogic(FrontierExplorer(robot_radius_m=0, min_frontier_cells=1),
                              max_failures=1, repeat_search=True)
        logic.resume()
        logic.step(make_grid(OPEN), 1, 0.5, 0.5)
        self.assertEqual(logic.goal_finished(False)[0], 'restart')
        self.assertTrue(logic.running)


if __name__ == "__main__":
    unittest.main()
