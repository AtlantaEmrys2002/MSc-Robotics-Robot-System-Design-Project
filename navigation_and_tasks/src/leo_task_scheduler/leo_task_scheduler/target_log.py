"""Target table for the mission (ROS-independent).

Keeps, for every block and bin the perception bridge has reported, the object pose
(where the object is, map frame) and the approach pose (where the robot parks to reach it),
how often they were updated and how far the object estimate has moved since it was
first reported. TargetViz (target_viz_node.py) feeds it and turns it into:

  * one CSV row per report or status change (a time series of object_pose and
    approach_pose for the verification evidence),
  * a fixed-width table printed in the log,
  * markers for RViz and Gazebo.

Each target can also carry the name of its measured colour (red / green / blue, from the
perception bridge), so a block and the bin it is matched to can be checked by eye.

object_pose  = the "overall target" of a stage: the block or bin itself.
approach_pose = the base parking pose Nav2 drives to (never the object position, which is
               occupied by the podium / bin).
"""
from dataclasses import dataclass, field
from math import cos, degrees, hypot, sin

BIN_PREFIX = 'bin:'

CSV_HEADER = [
    'time_s', 'event', 'kind', 'object_id', 'colour', 'status', 'phase',
    'object_x', 'object_y', 'approach_x', 'approach_y', 'approach_yaw_deg',
    'robot_x', 'robot_y', 'robot_yaw_deg', 'robot_to_approach_m',
    'shift_from_last_m', 'shift_from_first_m', 'updates',
]


@dataclass
class Entry:
    """Latest known poses of one block or bin."""

    object_id: str
    kind: str                      # 'block' or 'bin'
    color: str                     # colour key: a block's ID, or the block a bin belongs to
    shape: str
    obj: tuple                     # (x, y) map frame
    approach: tuple                # (x, y, yaw) map frame
    first_obj: tuple
    first_seen: float
    last_update: float
    updates: int = 1
    last_shift: float = 0.0
    status: str = 'queued'         # queued, active, completed, dropped, given_up, bin
    history: list = field(default_factory=list)   # past object (x, y), oldest first
    colour_name: str = ''          # measured colour (red / green / blue / unknown), '' = not yet

    @property
    def shift_from_first(self):
        """Distance (m) the object estimate has moved since it was first reported."""
        return hypot(self.obj[0] - self.first_obj[0], self.obj[1] - self.first_obj[1])


def kind_of(object_id, shape):
    """'bin' for bins (ID prefix 'bin:' or shape 'Bin'), otherwise 'block'."""
    if object_id.startswith(BIN_PREFIX) or shape.strip().lower() == 'bin':
        return 'bin'
    return 'block'


def map_to_world(x, y, yaw, origin):
    """Transform a map-frame pose into another planar frame.

    origin = (ox, oy, oyaw): pose of the map origin in the target frame (e.g. the Gazebo
    world). With SLAM the map origin is where the robot started, so this is the robot's
    spawn pose in Gazebo.
    """
    ox, oy, oyaw = origin
    c, s = cos(oyaw), sin(oyaw)
    return ox + c * x - s * y, oy + s * x + c * y, yaw + oyaw


class TargetLog:
    """Latest object and approach pose of every reported block and bin."""

    def __init__(self, history_length=50, move_epsilon_m=0.01):
        """history_length: object positions kept per target for the drift trail."""
        self.entries = {}
        self.history_length = int(history_length)
        self.eps = float(move_epsilon_m)
        self.pending_colours = {}  # colour names that arrived before their target

    def update(self, t, object_id, color, shape, obj, approach):
        """Store a report. Returns ('new' | 'moved' | 'same', entry)."""
        kind = kind_of(object_id, shape)
        entry = self.entries.get(object_id)
        if entry is None:
            entry = Entry(object_id, kind, color, shape, tuple(obj), tuple(approach),
                          tuple(obj), t, t, status='bin' if kind == 'bin' else 'queued')
            entry.history.append(tuple(obj))
            entry.colour_name = self.pending_colours.pop(object_id, '')
            self.entries[object_id] = entry
            return 'new', entry
        shift = hypot(obj[0] - entry.obj[0], obj[1] - entry.obj[1])
        moved = (shift > self.eps or
                 hypot(approach[0] - entry.approach[0],
                       approach[1] - entry.approach[1]) > self.eps)
        entry.obj, entry.approach = tuple(obj), tuple(approach)
        entry.shape = shape
        if color:   # an early bin report has no block yet: keep a known pairing
            entry.color = color
        entry.last_update = t
        entry.updates += 1
        entry.last_shift = shift
        if shift > self.eps:
            entry.history.append(tuple(obj))
            del entry.history[:-self.history_length]
        return ('moved' if moved else 'same'), entry

    def set_colour(self, object_id, name):
        """Store the colour name of a target. Returns the entry if it changed, else None."""
        entry = self.entries.get(object_id)
        if entry is None:
            self.pending_colours[object_id] = name
            return None
        if entry.colour_name == name:
            return None
        entry.colour_name = name
        return entry

    def pairs(self):
        """[(block, bin or None, verdict)] for every block, in report order.

        verdict: 'ok' (same colour name), 'MISMATCH', 'no bin yet' or '?' (a colour unknown).
        """
        out = []
        for block in sorted((e for e in self.entries.values() if e.kind == 'block'),
                            key=lambda e: e.first_seen):
            bin_ = self.bin_for(block)
            if bin_ is None:
                verdict = 'no bin yet'
            elif (block.colour_name in ('', 'unknown') or
                  bin_.colour_name in ('', 'unknown')):
                verdict = '?'
            else:
                verdict = 'ok' if block.colour_name == bin_.colour_name else 'MISMATCH'
            out.append((block, bin_, verdict))
        return out

    def set_status(self, status):
        """Apply the scheduler status (JSON dict). Returns entries whose status changed."""
        lists = {name: set(status.get(name) or ())
                 for name in ('completed', 'dropped', 'given_up', 'queued')}
        active = status.get('active_object')
        changed = []
        for entry in self.entries.values():
            if entry.kind == 'bin':
                continue
            new = entry.status
            if entry.object_id == active:
                new = 'active'
            elif entry.object_id in lists['completed']:
                new = 'completed'
            elif entry.object_id in lists['given_up']:
                new = 'given_up'
            elif entry.object_id in lists['dropped']:
                new = 'dropped'
            elif entry.object_id in lists['queued']:
                new = 'queued'
            if new != entry.status:
                entry.status = new
                changed.append(entry)
        return changed

    def bin_for(self, block):
        """The bin entry registered under this block's colour key, or None."""
        for entry in self.entries.values():
            if entry.kind == 'bin' and entry.color == block.color:
                return entry
        return None

    @staticmethod
    def robot_distance(entry, robot):
        """Straight-line distance (m) from the robot to the entry's approach pose."""
        if robot is None:
            return None
        return hypot(entry.approach[0] - robot[0], entry.approach[1] - robot[1])

    def csv_row(self, t, event, entry, robot, phase):
        """One CSV row (see CSV_HEADER)."""
        dist = self.robot_distance(entry, robot)
        r = robot if robot is not None else ('', '', None)
        return [
            '%.2f' % t, event, entry.kind, entry.object_id, entry.colour_name, entry.status,
            phase or '',
            '%.3f' % entry.obj[0], '%.3f' % entry.obj[1],
            '%.3f' % entry.approach[0], '%.3f' % entry.approach[1],
            '%.1f' % degrees(entry.approach[2]),
            '' if robot is None else '%.3f' % r[0],
            '' if robot is None else '%.3f' % r[1],
            '' if robot is None else '%.1f' % degrees(r[2]),
            '' if dist is None else '%.3f' % dist,
            '%.3f' % entry.last_shift, '%.3f' % entry.shift_from_first, entry.updates,
        ]

    def table(self, t, robot=None, phase=None):
        """Fixed-width text table of all targets (blocks first, then bins)."""
        head = ('%-14s %-7s %-5s %-9s %-16s %-23s %7s %7s %4s %6s'
                % ('id', 'colour', 'kind', 'status', 'object (x, y)', 'approach (x, y, yaw)',
                   'dist_m', 'shift_m', 'n', 'age_s'))
        lines = ['Targets at t=%.1f s%s' % (t, ' (phase: %s)' % phase if phase else ''),
                 head, '-' * len(head)]
        ordered = sorted(self.entries.values(),
                         key=lambda e: (e.kind != 'block', e.first_seen, e.object_id))
        for e in ordered:
            dist = self.robot_distance(e, robot)
            lines.append('%-14s %-7s %-5s %-9s %-16s %-23s %7s %7.2f %4d %6.1f' % (
                e.object_id[:14], e.colour_name or '-', e.kind, e.status,
                '(%5.2f, %5.2f)' % e.obj,
                '(%5.2f, %5.2f, %4.0f°)' % (
                    e.approach[0], e.approach[1], degrees(e.approach[2])),
                '-' if dist is None else '%.2f' % dist,
                e.shift_from_first, e.updates, t - e.last_update))
        if not self.entries:
            lines.append('(no blocks or bins reported yet)')
        for block, bin_, verdict in self.pairs():
            lines.append('%s %s block -> %s  [%s]' % (
                block.object_id, block.colour_name or '?',
                '%s %s bin' % (bin_.object_id, bin_.colour_name or '?') if bin_ else '-',
                verdict))
        return '\n'.join(lines)
