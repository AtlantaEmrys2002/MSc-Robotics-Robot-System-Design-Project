"""Pass / fail rules of the real-robot tests (no ROS: unit-tested offline).

The ROS nodes in this package only collect data (TF, topics, action results) and pass it
to these functions and classes. Test numbers refer to docs/test-procedure.md.
"""
from dataclasses import dataclass, field
from math import atan2, cos, hypot, pi, radians, sin

PASS, WARN, FAIL = 'PASS', 'WARN', 'FAIL'


def wrap(angle):
    """Angle wrapped to [-pi, pi)."""
    return (angle + pi) % (2.0 * pi) - pi


def relative_goal(start, dx, dy, dyaw):
    """Map pose (x, y, yaw) of a goal given in the start pose's frame (forward x, left y)."""
    x0, y0, yaw0 = start
    return (x0 + dx * cos(yaw0) - dy * sin(yaw0),
            y0 + dx * sin(yaw0) + dy * cos(yaw0),
            wrap(yaw0 + dyaw))


def parse_goals(text):
    """'x,y,yaw_deg;x,y,yaw_deg;...' -> [(x, y, yaw_rad), ...] (start frame)."""
    goals = []
    for part in text.split(';'):
        part = part.strip()
        if not part:
            continue
        values = [float(v) for v in part.split(',')]
        if len(values) != 3:
            raise ValueError('goal %r: expected x,y,yaw_deg' % part)
        goals.append((values[0], values[1], radians(values[2])))
    if not goals:
        raise ValueError('no goals given')
    return goals


def pose_error(goal, actual):
    """(position error m, absolute heading error rad) between two (x, y, yaw) poses."""
    return (hypot(actual[0] - goal[0], actual[1] - goal[1]),
            abs(wrap(actual[2] - goal[2])))


def judge_goal(nav_succeeded, goal, actual, xy_tol=0.05, yaw_tol=0.15):
    """T4: one Nav2 goal. Returns (status, position error, heading error, note)."""
    if actual is None:
        return FAIL, None, None, 'no robot pose (TF map -> base frame)'
    dist, dyaw = pose_error(goal, actual)
    if not nav_succeeded:
        return FAIL, dist, dyaw, 'Nav2 did not report success'
    if dist > xy_tol:
        return FAIL, dist, dyaw, 'position error above %.0f mm' % (xy_tol * 1000)
    if dyaw > yaw_tol:
        return FAIL, dist, dyaw, 'heading error above %.1f deg' % (yaw_tol * 180 / pi)
    return PASS, dist, dyaw, ''


def summarise_counts(statuses, required, of):
    """'k of n' rule: PASS if at least `required` of the first `of` results are PASS."""
    passed = sum(1 for s in statuses[:of] if s == PASS)
    return (PASS if passed >= required and len(statuses) >= of else FAIL), passed


# ----- T1 pre-flight --------------------------------------------------------------------

def judge_rate(rate_hz, minimum, name, missing=FAIL):
    """A topic rate check. Returns (status, note)."""
    if rate_hz is None or rate_hz <= 0.0:
        return missing, '%s: no messages' % name
    if rate_hz < minimum:
        return FAIL, '%s: %.1f Hz, expected at least %.1f Hz' % (name, rate_hz, minimum)
    return PASS, '%s: %.1f Hz' % (name, rate_hz)


def judge_slam_nodes(count):
    """Only one slam_toolbox may run (it publishes map -> odom)."""
    if count == 0:
        return WARN, 'no slam_toolbox running (fine if the test launch starts it; then do not add slam:=false)'
    if count == 1:
        return PASS, 'one slam_toolbox running (add slam:=false to the test launch commands)'
    return FAIL, '%d slam_toolbox nodes running: stop all but one' % count


def judge_clock_offset(offset_sec, limit=0.2):
    """Header stamp of a sensor message vs this computer's clock (two computers: chrony)."""
    if offset_sec is None:
        return WARN, 'clock offset not measured (no /scan)'
    if abs(offset_sec) > limit:
        return FAIL, ('/scan stamps are %.2f s off this computer\'s clock: synchronise the '
                      'clocks (chrony), otherwise Nav2 reports TF errors' % offset_sec)
    return PASS, 'clock offset to /scan %.3f s' % offset_sec


def judge_ros_env(env):
    """ROS_DOMAIN_ID and localhost-only settings that hide the other computer."""
    results = []
    domain = env.get('ROS_DOMAIN_ID', '') or '0 (unset)'
    results.append((PASS, 'ROS_DOMAIN_ID=%s (must be the same on the NUC)' % domain))
    if env.get('ROS_LOCALHOST_ONLY', '') == '1':
        results.append((FAIL, 'ROS_LOCALHOST_ONLY=1: other computers are not seen'))
    if env.get('ROS_AUTOMATIC_DISCOVERY_RANGE', '').upper() in ('LOCALHOST', 'OFF'):
        results.append((FAIL, 'ROS_AUTOMATIC_DISCOVERY_RANGE=%s: other computers are not seen'
                        % env['ROS_AUTOMATIC_DISCOVERY_RANGE']))
    return results


def overall(results):
    """Worst status of a list of (status, note)."""
    statuses = [s for s, _ in results]
    if FAIL in statuses:
        return FAIL
    if WARN in statuses:
        return WARN
    return PASS


# ----- T7 stuck recovery ----------------------------------------------------------------

@dataclass
class StallTracker:
    """When did the robot last make progress (move >= radius)? Mirrors Nav2's progress
    checker (required_movement_radius 0.05 m, movement_time_allowance 30 s)."""

    radius: float = 0.05
    anchor: tuple = None          # (x, y) of the last progress point
    anchor_time: float = None

    def update(self, t, x, y):
        """Feed a robot position; returns the time of the last progress."""
        if self.anchor is None or hypot(x - self.anchor[0], y - self.anchor[1]) >= self.radius:
            self.anchor, self.anchor_time = (x, y), t
        return self.anchor_time


def judge_recovery(stall_time, recovery_time, limit=30.0, grace=5.0):
    """T7: recovery must start within `limit` s of the last progress (Nav2 checks after
    exactly `limit` s, so `grace` s are allowed for the behaviour tree). Returns
    (status, seconds or None, note)."""
    if stall_time is None:
        return FAIL, None, 'the robot never moved: was the goal accepted?'
    if recovery_time is None:
        return FAIL, None, 'no recovery started'
    delay = recovery_time - stall_time
    if delay <= limit + grace:
        return PASS, delay, ''
    return FAIL, delay, 'recovery started %.1f s after the robot stopped (limit %.0f s)' % (
        delay, limit)


# ----- T8 / T9 exploration --------------------------------------------------------------

@dataclass
class ExplorationRecorder:
    """Collects /explore_coverage/status and robot positions during an exploration run."""

    start_time: float = None
    done_time: float = None
    max_coverage: float = 0.0
    passes: int = 0
    path_length: float = 0.0
    last_xy: tuple = None
    lite_states: list = field(default_factory=list)

    def status(self, t, snap):
        """Feed one coverage-gate status dict (JSON of /explore_coverage/status)."""
        if self.start_time is None and snap.get('requested'):
            self.start_time = t
        cov = snap.get('covered_fraction')
        if cov is not None:
            self.max_coverage = max(self.max_coverage, float(cov))
        self.passes = max(self.passes, int(snap.get('search_pass') or 0))
        lite = snap.get('explore_lite')
        if lite and (not self.lite_states or self.lite_states[-1] != lite):
            self.lite_states.append(lite)
        if snap.get('search_done') and self.done_time is None and self.start_time is not None:
            self.done_time = t

    def pose(self, x, y):
        """Feed a robot position (map frame) to measure the distance driven."""
        if self.last_xy is not None:
            step = hypot(x - self.last_xy[0], y - self.last_xy[1])
            if step < 1.0:                    # ignore jumps (map re-alignment)
                self.path_length += step
        self.last_xy = (x, y)

    def duration(self, now):
        """Seconds from the exploration request to 'search done' (or to now)."""
        if self.start_time is None:
            return None
        return (self.done_time if self.done_time is not None else now) - self.start_time

    def judge(self, now, time_limit):
        """T8 / T9. Returns (status, note)."""
        if self.start_time is None:
            return FAIL, 'exploration was never requested (/explore/resume)'
        if self.done_time is None:
            return FAIL, 'search not finished after %.0f s' % (now - self.start_time)
        if self.done_time - self.start_time > time_limit:
            return FAIL, 'search took %.0f s, limit %.0f s' % (
                self.done_time - self.start_time, time_limit)
        return PASS, ''


# ----- T12 / T13 full mission -----------------------------------------------------------

DELIVERY = ['NAVIGATING_TO_OBJECT', 'PICKING', 'NAVIGATING_TO_BIN', 'PLACING']
HALTED = ('COMPLETED', 'ERROR', 'STOPPED')


@dataclass
class MissionRecorder:
    """Collects /task_scheduler/status (JSON) during a mission."""

    states: list = field(default_factory=list)       # [(t, state)] on every change
    last: dict = field(default_factory=dict)
    end_time: float = None
    goals_after_end: int = 0
    shutdown_requested: bool = False     # /system/shutdown received (RQ4.4)

    def status(self, t, snap):
        """Feed one scheduler status dict."""
        self.last = snap
        state = snap.get('state')
        if not self.states or self.states[-1][1] != state:
            self.states.append((t, state))
            if state in HALTED and self.end_time is None:
                self.end_time = t

    def nav_goal_started(self, t):
        """A new Nav2 goal was accepted at time t."""
        if self.end_time is not None and t > self.end_time + 1.0:
            self.goals_after_end += 1

    @property
    def finished(self):
        """True once the scheduler is COMPLETED, ERROR or STOPPED."""
        return self.end_time is not None

    def deliveries(self):
        """Number of block -> bin trips seen: NAVIGATING_TO_OBJECT followed later by
        NAVIGATING_TO_BIN before the next NAVIGATING_TO_OBJECT.

        Only the two long driving states are required: the scheduler can pass through
        several short states (PICKING, CHECKING_BIN, PLACING) within one 0.1 s tick, so
        they do not always appear in the published status."""
        count, going_to_object = 0, False
        for _, state in self.states:
            if state == 'NAVIGATING_TO_OBJECT':
                going_to_object = True
            elif state == 'NAVIGATING_TO_BIN' and going_to_object:
                count += 1
                going_to_object = False
        return count

    def judge(self, expect='all_delivered', time_limit=1200.0):
        """T12 (expect all_delivered) / T13 (expect search_exhausted).

        Returns a list of (status, note), one per check."""
        snap = self.last
        out = []
        state, outcome = snap.get('state'), snap.get('outcome')
        if state == 'COMPLETED' and outcome == expect:
            out.append((PASS, 'COMPLETED, outcome %s' % outcome))
        else:
            out.append((FAIL, 'final state %s, outcome %s (expected COMPLETED, %s)%s' % (
                state, outcome, expect,
                ', error: %s' % snap['error'] if snap.get('error') else '')))
        done = len(snap.get('completed') or [])
        expected = snap.get('expected_targets') or 3
        if expect == 'all_delivered':
            status = PASS if done >= expected else FAIL
            out.append((status, 'blocks delivered: %d of %d' % (done, expected)))
        else:
            out.append((PASS if done < expected else WARN,
                        'blocks delivered: %d of %d' % (done, expected)))
            if 'RETURNING_HOME' in [s for _, s in self.states]:
                out.append((PASS, 'returned to the start (RETURNING_HOME)'))
            else:
                out.append((FAIL, 'never went RETURNING_HOME'))
        trips = self.deliveries()
        out.append((PASS if trips >= done else WARN,
                    'block -> bin trips seen in the status: %d (delivered %d)' % (trips, done)))
        bins = snap.get('bins') or {}
        out.append((PASS if len(bins) >= 3 else WARN,
                    'bins recorded in the map: %s' % (
                        ', '.join('%s (%.2f, %.2f)' % (c, p[0], p[1]) for c, p in bins.items())
                        or 'none')))
        elapsed = snap.get('elapsed_sec')
        if elapsed is None:
            out.append((WARN, 'mission time unknown'))
        else:
            out.append((PASS if elapsed <= time_limit else FAIL,
                        'mission time %.0f s (limit %.0f s)' % (elapsed, time_limit)))
        if expect == 'all_delivered':
            if self.shutdown_requested or 'SHUTTING_DOWN' in [s for _, s in self.states]:
                out.append((PASS, 'shutdown requested after the last block (/system/shutdown)'))
            else:
                out.append((WARN, 'no shutdown request on /system/shutdown '
                                  '(shutdown_on_complete: false?)'))
        out.append((PASS if self.goals_after_end == 0 else FAIL,
                    'Nav2 goals after the end: %d' % self.goals_after_end))
        return out

    def timeline(self):
        """[(seconds from the first state, state)]."""
        if not self.states:
            return []
        t0 = self.states[0][0]
        return [(round(t - t0, 1), s) for t, s in self.states]


def heading(x0, y0, x1, y1):
    """Bearing from (x0, y0) to (x1, y1)."""
    return atan2(y1 - y0, x1 - x0)
