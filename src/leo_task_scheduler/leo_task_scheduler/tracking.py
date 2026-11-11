"""Turn per-frame detections (already in the map frame) into stable blocks and bins.

Perception reports what it sees in each camera frame. The scheduler needs one stable ID
per block and one position per bin colour. This module:

  * merges repeated detections of the same block (within `assoc_radius_m`, whatever
    colour label they got: a label can flicker between neighbouring classes under
    changing light) into one track with a stable ID like "hue_015_1", and averages its
    position; the block's colour label is the one seen most often;
  * only reports a block or bin after `min_hits` detections (one-frame false positives
    are ignored; perception gives no confidence score, so this is the only filter);
  * ignores block detections near a known bin (a block that has already been delivered
    is still visible inside its bin) and near the robot (the block being carried);
  * keeps one bin per colour (C4: one bin for each block colour);
  * matches blocks to bins by colour similarity when their labels differ (colours are
    not known in advance, and a matte bin may be classed differently from its glossy
    block). With all bins seen, every block colour gets the closest bin in a one-to-one
    assignment; before that, only a clearly close bin is used. The match is reported
    to the scheduler as an extra bin entry under the block's label (an "alias").

Colour names are normalised like the scheduler does (strip + lower case).
Pure Python, no ROS.
"""
from dataclasses import dataclass, field
from itertools import permutations
from math import hypot

from .colour import ColourFeature


def normalize_color(name):
    return name.strip().lower()


@dataclass
class Track:
    ident: str
    kind: str
    color: str
    x: float
    y: float
    hits: int = 1
    last_seen: float = 0.0
    last_reported: float = None
    shape: str = ''         # last shape reported by perception (for the arm's grasp)
    votes: dict = field(default_factory=dict)    # colour label -> detections
    feature: object = None  # ColourFeature (average colour), when HSV is given
    alias_of: str = ''      # for alias bin entries: the bin label they point to

    def update(self, x, y, stamp):
        self.hits += 1
        w = 1.0 / min(self.hits, 20)  # running mean, slowly forgetting very old samples
        self.x += (x - self.x) * w
        self.y += (y - self.y) * w
        self.last_seen = max(self.last_seen, stamp)


class DetectionTracker:
    def __init__(self, assoc_radius_m=0.3, min_hits=3,
                 bin_exclusion_radius_m=0.35, robot_exclusion_radius_m=0.45,
                 report_period_s=3.0, bin_moved_m=0.1, expected_bins=3,
                 alias_max_distance=0.25, colour_space=(180.0, 255.0, 60.0)):
        if assoc_radius_m <= 0 or min_hits < 1:
            raise ValueError('Invalid tracker parameters')
        self.assoc_radius = assoc_radius_m
        self.min_hits = min_hits
        self.bin_exclusion = bin_exclusion_radius_m
        self.robot_exclusion = robot_exclusion_radius_m
        self.report_period = report_period_s
        self.bin_moved = bin_moved_m
        self.blocks = []
        self.bins = {}            # colour -> Track
        self.bin_reported = {}    # colour -> (x, y) last position accepted by the scheduler
        self.expected_bins = expected_bins
        self.alias_max = alias_max_distance
        self.colour_space = colour_space   # (hue_max, sv_max, min_saturation)
        self.aliases = {}         # block label -> alias Track (a bin under that label)
        self._counters = {}

    def _new_block_id(self, color):
        self._counters[color] = self._counters.get(color, 0) + 1
        return '%s_%d' % (color.replace(' ', '_'), self._counters[color])

    def near_bin(self, x, y):
        return any(hypot(x - b.x, y - b.y) < self.bin_exclusion for b in self.bins.values())

    def _colour(self, track, color, hsv):
        track.votes[color] = track.votes.get(color, 0) + 1
        if hsv is not None:
            if track.feature is None:
                track.feature = ColourFeature(*self.colour_space)
            track.feature.add(*hsv)

    def add(self, kind, color, x, y, stamp, robot_xy=None, hsv=None):
        """Add one map-frame detection. Returns the track it was merged into, or None.

        hsv: the measured (h, s, v), used to match blocks to bins of a different label.
        """
        if kind not in ('block', 'bin') or not isinstance(color, str) or not color.strip():
            return None
        color = normalize_color(color)
        if kind == 'bin':
            track = self.bins.get(color)
            if track is None:
                track = self.bins[color] = Track('bin_' + color, 'bin', color, x, y,
                                                 last_seen=stamp)
            else:
                track.update(x, y, stamp)
            self._colour(track, color, hsv)
            return track
        if robot_xy is not None and hypot(x - robot_xy[0], y - robot_xy[1]) < self.robot_exclusion:
            return None  # probably the block in the gripper
        if self.near_bin(x, y):
            return None  # a delivered block inside its bin
        best = None
        for track in self.blocks:   # same place = same block, whatever its label now
            d = hypot(x - track.x, y - track.y)
            if d < self.assoc_radius and (best is None or d < best[0]):
                best = (d, track)
        if best is not None:
            track = best[1]
            track.update(x, y, stamp)
            self._colour(track, color, hsv)
            if track.last_reported is None:   # label still free to change before reporting
                track.color = max(track.votes, key=track.votes.get)
            return track
        track = Track(self._new_block_id(color), 'block', color, x, y, last_seen=stamp)
        self._colour(track, color, hsv)
        self.blocks.append(track)
        return track

    # ----- matching blocks to bins of a different label ---------------------------------

    def _block_colours(self):
        """label -> merged ColourFeature over confirmed blocks with that label."""
        out = {}
        for t in self.blocks:
            if t.hits < self.min_hits or t.feature is None:
                continue
            out[t.color] = t.feature if t.color not in out else out[t.color].merged(t.feature)
        return out

    def update_aliases(self):
        """Point every block label without a same-label bin at the most similar bin."""
        bins = {c: t for c, t in self.bins.items()
                if t.hits >= self.min_hits and t.feature is not None}
        blocks = {c: f for c, f in self._block_colours().items() if c not in bins}
        free = [c for c in bins if c not in self._block_colours()]
        wanted = {}
        if blocks and free:
            labels = sorted(blocks)
            if len(bins) >= self.expected_bins and len(labels) <= len(free):
                # All bins seen: one-to-one assignment with the smallest total distance.
                best = min(permutations(free, len(labels)),
                           key=lambda perm: sum(blocks[l].distance(bins[b].feature)
                                                for l, b in zip(labels, perm)))
                wanted = dict(zip(labels, best))
            else:
                for label in labels:
                    d, b = min((blocks[label].distance(bins[b].feature), b) for b in free)
                    if d <= self.alias_max:
                        wanted[label] = b
        for label, b in wanted.items():
            src = bins[b]
            alias = self.aliases.get(label)
            if alias is None or alias.alias_of != b:
                alias = self.aliases[label] = Track('bin_%s_as_%s' % (b, label), 'bin', label,
                                                    src.x, src.y, hits=src.hits,
                                                    last_seen=src.last_seen, alias_of=b)
                self.bin_reported.pop(label, None)   # (re)send under the block's label
            alias.x, alias.y, alias.last_seen = src.x, src.y, src.last_seen

    def due_reports(self, now):
        """Tracks to (re)send to the scheduler now.

        Blocks are re-sent every `report_period_s` while still being seen: the scheduler
        rejects duplicates harmlessly, and re-sending lets it re-queue a block it dropped
        because the detection went stale. Bins are sent until accepted, and again if
        their position moves by more than `bin_moved_m`.
        """
        due = []
        for track in self.blocks:
            if track.hits < self.min_hits or self.near_bin(track.x, track.y):
                continue
            seen_since = track.last_reported is None or track.last_seen > track.last_reported
            if seen_since and (track.last_reported is None
                               or now - track.last_reported >= self.report_period):
                due.append(track)
        self.update_aliases()
        for color, track in list(self.bins.items()) + list(self.aliases.items()):
            if track.hits < self.min_hits:
                continue
            last = self.bin_reported.get(color)
            if last is None or hypot(track.x - last[0], track.y - last[1]) > self.bin_moved:
                if track.last_reported is None or now - track.last_reported >= self.report_period:
                    due.append(track)
        return due

    def mark_reported(self, track, now, accepted):
        track.last_reported = now
        if track.kind == 'bin' and accepted:
            self.bin_reported[track.color] = (track.x, track.y)
