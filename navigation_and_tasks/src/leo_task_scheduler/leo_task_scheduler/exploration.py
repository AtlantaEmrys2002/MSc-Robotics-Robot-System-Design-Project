"""ROS-independent decision logic of the frontier explorer.

The explorer is driven by the scheduler (see core.py):
  * resume()  when the scheduler publishes True on /explore/resume (SEARCHING)
  * pause()   when it publishes False (a block was reported, or the mission halted)
While running, it picks the nearest reachable frontier on the live SLAM map, sends it to
Nav2, and repeats. It reports "search exhausted" (RQ4.4.1) only when

  * no frontier is found on `empty_maps_required` different map updates in a row
    (one empty result can just mean the map has not been updated yet), or
  * `max_failures` frontier goals in a row could not be reached.

Then, by default (repeat_search=True, team decision 2026-11-06), it forgets what the camera
has covered and starts a new search pass, so the robot keeps searching until the scheduler's
time limit. With repeat_search=False it reports "search exhausted" once and never explores
again in this mission.

With a CameraCoverage, "explored" means "seen by the camera", not just "mapped by the
lidar" (see coverage.py): the lidar maps far beyond the range at which blocks can be
recognised, so lidar-only frontiers would end the search too early.
"""
from math import hypot


class ExplorerLogic:
    """ROS-independent decision logic of the legacy Python frontier explorer.

    Driven by the scheduler through resume()/pause(); reports the end of the search
    (RQ4.4.1) or starts a new search pass when repeat_search is set.
    """
    def __init__(self, explorer, empty_maps_required=2, max_failures=8,
                 blacklist_radius_m=0.5, revisit_radius_m=0.3, coverage=None,
                 repeat_search=False):
        """@param explorer             FrontierExplorer used to choose goals.
        @param empty_maps_required  Map updates in a row without a frontier before the search ends.
        @param max_failures         Unreachable goals in a row before the search ends.
        @param blacklist_radius_m   Radius ignored around an unreachable goal.
        @param revisit_radius_m     A frontier this close to the last reached one is blacklisted.
        @param coverage             Optional CameraCoverage (search what the camera has not seen).
        @param repeat_search        Start a new pass instead of reporting the end of the search.
        @throws ValueError for invalid counts or radii.
        """
        if empty_maps_required < 1 or max_failures < 1:
            raise ValueError('empty_maps_required and max_failures must be at least 1')
        if blacklist_radius_m <= 0 or revisit_radius_m < 0:
            raise ValueError('Invalid radii')
        self.explorer = explorer
        self.coverage = coverage
        self.repeat_search = repeat_search
        self.passes = 1  # current search pass
        self.empty_maps_required = empty_maps_required
        self.max_failures = max_failures
        self.blacklist_radius = blacklist_radius_m
        self.revisit_radius = revisit_radius_m
        self.running = False
        self.done = False
        self.done_reason = ''
        self.goal = None           # FrontierGoal sent to Nav2 and not finished yet
        self.failures = 0          # consecutive unreachable frontier goals
        self.empty_maps = 0
        self.last_empty_map = None
        self.last_reached = None
        self.goals_sent = 0

    def resume(self):
        """Start or continue exploring unless the search is already finished. Returns whether it runs."""
        if not self.done:
            self.running = True
        return self.running

    def pause(self):
        """Stop exploring. Returns the goal that was in progress, which must be cancelled."""
        self.running = False
        goal, self.goal = self.goal, None
        return goal

    def _finish_search(self, reason):
        """('done', reason), or ('restart', reason) when a new search pass begins."""
        self.goal = None
        if self.repeat_search:
            self.passes += 1
            if self.coverage is not None:
                self.coverage.covered.clear()
            self.explorer.blacklist.clear()
            self.failures = 0
            self.empty_maps = 0
            self.last_empty_map = None
            self.last_reached = None
            self.done_reason = reason
            return ('restart', reason)
        self.done, self.done_reason = True, reason
        self.running = False
        return ('done', reason)

    def observe(self, grid, robot_x, robot_y, robot_yaw):
        """Record what the camera sees now. Call regularly, also while paused/delivering."""
        if self.coverage is not None:
            self.coverage.observe(grid, robot_x, robot_y, robot_yaw)

    def step(self, grid, map_id, robot_x, robot_y):
        """Returns ('goal', FrontierGoal), ('done' | 'restart', reason) or None."""
        if not self.running or self.done or self.goal is not None:
            return None
        if self.coverage is not None:
            grid = self.coverage.search_view(grid)
        goal = self.explorer.choose(grid, robot_x, robot_y)
        if goal is None:
            if self.explorer.last_reason != 'no_frontier':
                return None  # e.g. robot cell not free in this map: not evidence of done
            if map_id != self.last_empty_map:
                self.last_empty_map = map_id
                self.empty_maps += 1
            if self.empty_maps >= self.empty_maps_required:
                return self._finish_search('no reachable frontier left')
            return None
        self.empty_maps = 0
        self.last_empty_map = None
        if self.last_reached is not None and hypot(
                goal.x - self.last_reached[0], goal.y - self.last_reached[1]) < self.revisit_radius:
            # Reached this frontier already and it is still there (e.g. space behind a net
            # that the lidar cannot resolve): do not go back to it.
            self.explorer.blacklist_goal(goal.x, goal.y, self.blacklist_radius)
            return None
        self.goal = goal
        self.goals_sent += 1
        return ('goal', goal)

    def goal_finished(self, success):
        """Result of the current Nav2 goal. Returns ('done' | 'restart', reason) or None."""
        goal, self.goal = self.goal, None
        if goal is None:
            return None  # result of a goal that was paused/cancelled: ignore
        if success:
            self.failures = 0
            self.last_reached = (goal.x, goal.y)
            return None
        self.failures += 1
        self.explorer.blacklist_goal(goal.x, goal.y, self.blacklist_radius)
        if self.failures >= self.max_failures:
            return self._finish_search('%d frontier goals in a row unreachable' % self.failures)
        return None

    def snapshot(self):
        """JSON-serialisable state for the explorer's ~/status topic."""
        return {
            'running': self.running,
            'search_exhausted': self.done,
            'reason': self.done_reason,
            'goal': None if self.goal is None else [round(self.goal.x, 2), round(self.goal.y, 2)],
            'goals_sent': self.goals_sent,
            'search_pass': self.passes,
            'consecutive_failures': self.failures,
            'blacklisted': len(self.explorer.blacklist),
        }
