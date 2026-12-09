"""Turn / goal event detection for the navigation logger (ROS-independent).

The hardware team wants to see, whenever the robot changes direction, where it is and
where it is going (to tune and train the drive). TurnLog is fed the robot pose
regularly and the current navigation target whenever it changes, and returns the events
to print:

  goal  a new navigation target was set
  turn  the heading has changed by at least `turn_threshold_deg` since the last event
        (a direction change, including turning on the spot)
  stop  the robot has come to rest after moving (pose where it stopped)
  state the mission phase changed (e.g. exploring -> going_to_block)

Every event also carries the mission phase (`status`, see phase()), whether the robot
is carrying a block and which block it is working on.

Each event carries the current pose, the target pose, the straight-line distance to
the target and the bearing from the robot to the target.
"""
from dataclasses import dataclass
from math import atan2, degrees, hypot, pi, radians

# Scheduler state -> short phase name for the log (hardware team).
PHASES = {
    'IDLE': 'idle',
    'SURVEYING_BINS': 'looking_for_bins',   # start: look round for the bins first
    'SEARCHING': 'exploring',
    'NAVIGATING_TO_OBJECT': 'going_to_block',     # a block was detected
    'PICKING': 'picking',
    'NAVIGATING_TO_BIN': 'carrying_to_bin',
    'CHECKING_BIN': 'carrying_to_bin',
    'NAVIGATING_TO_BIN_AREA': 'carrying_to_start_area',
    'WAITING_FOR_BIN': 'looking_for_bin',
    'PLACING': 'placing',
    'RETURNING_HOME': 'returning_home',
    'SHUTTING_DOWN': 'finished',
    'COMPLETED': 'finished',
    'STOPPED': 'stopped',
    'ERROR': 'error',
}


def phase(state):
    """Short mission-phase name for a scheduler state (e.g. SEARCHING -> 'exploring')."""
    return PHASES.get(state, (state or 'unknown').lower())


def wrap(a):
    """Wrap an angle to [-pi, pi)."""
    return (a + pi) % (2 * pi) - pi


@dataclass
class Event:
    """One logged navigation event: goal, turn, stop or state.

    Carries the time, current pose, target pose, angle turned and the mission context
    (phase, whether a block is carried, block ID).
    """
    t: float
    kind: str          # 'goal' | 'turn' | 'stop'
    x: float
    y: float
    yaw: float
    target: tuple      # (x, y, yaw) or None
    turned_deg: float = 0.0
    status: str = ''   # mission phase, e.g. exploring / going_to_block / carrying_to_bin
    carrying: object = None   # True / False / None (unknown)
    block: str = ''    # block the robot is working on

    @property
    def distance(self):
        """Straight-line distance to the target (m), or None without a target."""
        if self.target is None:
            return None
        return hypot(self.target[0] - self.x, self.target[1] - self.y)

    @property
    def bearing_deg(self):
        """Direction of the target seen from the robot, relative to the robot heading."""
        if self.target is None or self.distance < 1e-6:
            return None
        return degrees(wrap(atan2(self.target[1] - self.y, self.target[0] - self.x)
                            - self.yaw))

    def text(self):
        """One-line human-readable description of the event."""
        cur = 'current (%.2f, %.2f, %.0f deg)' % (self.x, self.y, degrees(self.yaw))
        if self.target is None:
            tgt = 'target none'
        else:
            tgt = 'target (%.2f, %.2f, %.0f deg) dist %.2f m bearing %+.0f deg' % (
                self.target[0], self.target[1], degrees(self.target[2]), self.distance,
                self.bearing_deg or 0.0)
        extra = ' turned %+.0f deg' % self.turned_deg if self.kind == 'turn' else ''
        status = ' [%s%s%s]' % (self.status or '?', ', carrying' if self.carrying else '',
                                (' ' + self.block) if self.block else '')
        return '%-5s %s -> %s%s%s' % (self.kind.upper(), cur, tgt, extra, status)

    def csv_row(self):
        """The event as a CSV row matching CSV_HEADER."""
        tx = ty = tyaw = dist = bearing = ''
        if self.target is not None:
            tx, ty, tyaw = ('%.3f' % self.target[0], '%.3f' % self.target[1],
                            '%.1f' % degrees(self.target[2]))
            dist = '%.3f' % self.distance
            bearing = '' if self.bearing_deg is None else '%.1f' % self.bearing_deg
        carrying = '' if self.carrying is None else ('yes' if self.carrying else 'no')
        return [('%.3f' % self.t), self.kind, self.status, carrying, self.block,
                '%.3f' % self.x, '%.3f' % self.y,
                '%.1f' % degrees(self.yaw), tx, ty, tyaw, dist, bearing,
                '%.1f' % self.turned_deg]


CSV_HEADER = ['time_s', 'event', 'status', 'carrying', 'block',
              'current_x', 'current_y', 'current_yaw_deg',
              'target_x', 'target_y', 'target_yaw_deg', 'distance_m',
              'bearing_to_target_deg', 'turned_deg']


class TurnLog:
    """Detects goal, turn, stop and state events from a stream of robot poses (ROS-independent)."""
    def __init__(self, turn_threshold_deg=30.0, still_speed=0.02, still_time=1.0,
                 same_target_m=0.05):
        """@param turn_threshold_deg  Heading change that counts as a turn.
        @param still_speed         Linear (m/s) and angular (rad/s) speed below which the robot is still.
        @param still_time          Time the robot must be still before a 'stop' event (s).
        @param same_target_m       A target closer than this to the previous one is not a new goal.
        """
        self.threshold = radians(turn_threshold_deg)
        self.still_speed = still_speed      # m/s and rad/s below which the robot is still
        self.still_time = still_time
        self.same_target = same_target_m
        self.target = None
        self.ref_yaw = None                 # heading at the last event
        self.last = None                    # (t, x, y, yaw) of the previous pose
        self.still_since = None
        self.moving = False
        self.status, self.carrying, self.block = '', None, ''
        self.pose_now = None

    def _stamp(self, events):
        for e in events:
            e.status, e.carrying, e.block = self.status, self.carrying, self.block
        return events

    def set_status(self, t, state, carrying=None, block=''):
        """Scheduler status update; logs a 'state' event when the phase changes."""
        new = phase(state)
        changed = new != self.status
        self.status, self.carrying, self.block = new, carrying, block or ''
        if not changed or self.pose_now is None:
            return []
        x, y, yaw = self.pose_now
        return self._stamp([Event(t, 'state', x, y, yaw, self.target)])

    def set_target(self, t, target, pose):
        """A navigation target (x, y, yaw) was set; pose is the current (x, y, yaw)."""
        if self.target is not None and target is not None and \
                hypot(target[0] - self.target[0], target[1] - self.target[1]) < self.same_target \
                and abs(wrap(target[2] - self.target[2])) < radians(5):
            return []                       # the planner re-published the same goal
        self.target = target
        if pose is None:
            return []
        self.ref_yaw = pose[2]
        return self._stamp([Event(t, 'goal', pose[0], pose[1], pose[2], target)])

    def update(self, t, x, y, yaw):
        """Feed the current pose at time t; returns the turn/stop events it triggers."""
        self.pose_now = (x, y, yaw)
        events = []
        if self.ref_yaw is None:
            self.ref_yaw = yaw
        turned = wrap(yaw - self.ref_yaw)
        if abs(turned) >= self.threshold - 1e-6:
            events.append(Event(t, 'turn', x, y, yaw, self.target, degrees(turned)))
            self.ref_yaw = yaw
        if self.last is not None and t > self.last[0]:
            dt = t - self.last[0]
            speed = hypot(x - self.last[1], y - self.last[2]) / dt
            rate = abs(wrap(yaw - self.last[3])) / dt
            if speed > self.still_speed or rate > self.still_speed:
                self.moving = True
                self.still_since = None
            elif self.moving:
                self.still_since = t if self.still_since is None else self.still_since
                if t - self.still_since >= self.still_time:
                    self.moving = False
                    events.append(Event(t, 'stop', x, y, yaw, self.target))
                    self.ref_yaw = yaw
        self.last = (t, x, y, yaw)
        return self._stamp(events)
