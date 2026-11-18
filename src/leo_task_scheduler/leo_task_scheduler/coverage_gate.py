"""Camera-coverage gate in front of explore_lite (m-explore-ros2). ROS-independent logic.

explore_lite is a mature lidar frontier explorer: it drives to the border between known
and unknown cells of the map it is given, until no frontier is left. On its own it would
stop as soon as the lidar has mapped the arena, long before the forward-looking camera
has looked everywhere (tests/test_mock_mission.py: 0 of 3 blocks found).

So explore_lite is not given the SLAM map but a *coverage map* made here:
  * free cells the camera has not looked at yet are marked unknown (coverage.py), so
    explore_lite's frontiers lead the camera to unseen floor;
  * cells outside the arena bounds are marked occupied, so it never explores through
    gaps in the arena walls.

The gate also sits between the scheduler and explore_lite:
  * explore_lite starts exploring as soon as it receives a map, so the map is withheld
    until the scheduler first asks for exploration;
  * pause/resume requests are forwarded only when they change (explore_lite's pause
    cancels all Nav2 goals, so it must never be repeated while the scheduler drives);
  * when explore_lite reports EXPLORATION_COMPLETE, the gate starts a new search pass
    (clears the coverage, team decision: search until the 20 min limit), or, with
    repeat_search: false, tells the scheduler that the search is exhausted.
"""
from .frontier_exploration import UNKNOWN, Grid

OCCUPIED = 100

STARTED = 'exploration_started'
IN_PROGRESS = 'exploration_in_progress'
PAUSED = 'exploration_paused'
COMPLETE = 'exploration_complete'


class CoverageGate:
    """ROS-independent logic of the explore_coverage node in front of explore_lite.

    Event methods (request, status) return a list of actions for the node:
    ('forward', bool) publish pause/resume to explore_lite; ('resume_later',) resume after a
    short delay; ('new_pass',) a new search pass started; ('search_done',) call the
    scheduler's finish_input service once (RQ4.4.1).
    """
    def __init__(self, coverage=None, bounds=None, repeat_search=False, min_pass_sec=15.0,
                 max_quick_completions=3):
        """@param coverage               CameraCoverage, or None to forward the plain SLAM map.
        @param bounds                 Optional arena box [x_min, x_max, y_min, y_max] (map frame).
        @param repeat_search          Start a new search pass instead of reporting the end.
        @param min_pass_sec           A completion sooner than this after a (re)start is retried.
        @param max_quick_completions  Quick completions in a row accepted as a real end of search.
        @throws ValueError for malformed bounds.
        """
        if bounds is not None and (len(bounds) != 4 or bounds[0] >= bounds[1]
                                   or bounds[2] >= bounds[3]):
            raise ValueError('bounds must be [x_min, x_max, y_min, y_max]')
        self.coverage = coverage
        self.bounds = bounds
        self.repeat_search = repeat_search
        self.min_pass_sec = min_pass_sec
        self.max_quick = max_quick_completions
        self.want = False          # what the scheduler asked for last
        self.released = False      # the coverage map has been given to explore_lite
        self.forwarded = None      # last pause/resume sent to explore_lite
        self.passes = 1
        self.pass_started = None
        self.quick = 0             # completions shortly after a (re)start
        self.done = False          # search exhausted and reported (repeat_search false)
        self.lite_status = None

    # ----- map -------------------------------------------------------------------------

    def observe(self, grid: Grid, x, y, yaw):
        """Mark what the camera sees from the robot pose (x, y, yaw) on `grid`."""
        if self.coverage is not None:
            self.coverage.observe(grid, x, y, yaw)

    def search_map(self, grid: Grid):
        """Occupancy data for explore_lite: unseen free cells unknown, outside bounds occupied."""
        view = self.coverage.search_view(grid) if self.coverage is not None else grid
        if self.bounds is None:
            return tuple(view.data)
        x0, x1, y0, y1 = self.bounds
        data = list(view.data)
        w = grid.width
        for i in range(len(data)):
            wx, wy = grid.world(i % w, i // w)
            if not (x0 <= wx <= x1 and y0 <= wy <= y1):
                data[i] = OCCUPIED
        return tuple(data)

    def covered_fraction(self, grid: Grid):
        """Fraction of free cells seen by the camera (0 without coverage)."""
        return 0.0 if self.coverage is None else self.coverage.covered_fraction(grid)

    # ----- events (each returns a list of actions for the node) -------------------------
    # ('forward', bool)  publish pause/resume to explore_lite
    # ('resume_later',)  publish resume to explore_lite after a short delay (new pass)
    # ('search_done',)   call the scheduler's finish_input service once

    def _forward(self, value):
        if self.forwarded == value:
            return []
        self.forwarded = value
        return [('forward', value)]

    def request(self, want, now):
        """The scheduler published /explore/resume."""
        self.want = bool(want)
        if self.done:
            return []
        if self.want and not self.released:
            # explore_lite starts on its own when it receives the first map.
            self.released = True
            self.forwarded = True
            self.pass_started = now
            return []
        if not self.released:
            return []
        if self.want:
            self.pass_started = now
        return self._forward(self.want)

    def status(self, status, now):
        """explore_lite published explore/status."""
        self.lite_status = status
        if status in (STARTED, IN_PROGRESS) and self.released and not self.want:
            # Started (or resumed) while the scheduler wants it paused, e.g. explore_lite
            # came up late: pause it now.
            self.forwarded = None
            return self._forward(False)
        if status != COMPLETE or not self.released:
            return []
        self.forwarded = False          # explore_lite stopped itself
        if not self.want or self.done:
            return []
        if not self.repeat_search:
            self.done = True
            return [('search_done',)]
        quick = self.pass_started is not None and now - self.pass_started < self.min_pass_sec
        self.quick = self.quick + 1 if quick else 0
        if quick and self.quick < self.max_quick:
            # Probably the map was not ready yet (e.g. right after start): try again
            # without forgetting what the camera has seen.
            self.pass_started = now
            self.forwarded = True
            return [('resume_later',)]
        self.quick = 0
        self.passes += 1
        self.pass_started = now
        if self.coverage is not None:
            self.coverage.covered.clear()   # look at everything again
        self.forwarded = True
        return [('new_pass',), ('resume_later',)]

    def snapshot(self):
        """JSON-serialisable state for the node's ~/status topic."""
        return {
            'requested': self.want,
            'map_released': self.released,
            'explore_lite': self.lite_status,
            'search_pass': self.passes,
            'search_done': self.done,
        }
