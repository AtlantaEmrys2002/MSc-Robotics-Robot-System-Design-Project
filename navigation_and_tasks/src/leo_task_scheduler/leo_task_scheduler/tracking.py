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
    """Normalise a colour label as the scheduler does (strip, lower case)."""
    return name.strip().lower()


@dataclass
class Track:
    """One tracked block or bin in the map frame.

    @param ident          Stable ID (e.g. 'hue_015_1' for a block, 'bin_2' for a bin).
    @param kind           'block' or 'bin'.
    @param color          Colour label (the most frequently seen one).
    @param x,y            Running-mean position (m, map frame).
    @param hits           Number of detections merged into this track.
    @param last_seen      Time of the latest detection (s).
    @param last_reported  Time it was last sent to the scheduler, or None.
    @param shape          Last shape reported by perception (passed to the arm).
    @param votes          Colour label -> number of detections.
    @param feature        Average colour (ColourFeature), when HSV is given.
    @param alias_of       For alias bin entries: the physical bin they refer to.
    """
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

    def update(self, x, y, stamp, memory=20):
        """Merge a new detection: running-mean position over about the last `memory`
        detections (older samples are slowly forgotten) and last-seen time."""
        self.hits += 1
        w = 1.0 / min(self.hits, memory)
        self.x += (x - self.x) * w
        self.y += (y - self.y) * w
        self.last_seen = max(self.last_seen, stamp)


class DetectionTracker:
    """Merges per-frame map-frame detections into stable block and bin tracks.

    See the module description for the association, filtering and block-to-bin matching
    rules (RQ3.9.2: each object is added only once).
    """
    def __init__(self, assoc_radius_m=0.3, min_hits=3,
                 bin_exclusion_radius_m=0.35, robot_exclusion_radius_m=0.45,
                 report_period_s=3.0, bin_moved_m=0.1, expected_bins=3,
                 alias_max_distance=0.25, alias_sure_distance=0.08,
                 colour_space=(180.0, 255.0, 60.0, 50.0),
                 bin_assoc_radius_m=0.2, bin_memory_hits=8):
        """@param assoc_radius_m            Detections closer than this belong to the same block.
        @param min_hits                  Detections needed before an object is reported.
        @param bin_exclusion_radius_m    Ignore block detections this close to a known bin.
        @param robot_exclusion_radius_m  Ignore block detections this close to the robot (carried block).
        @param report_period_s           Minimum time between reports of the same track.
        @param bin_moved_m               Re-send a bin if it moves further than this.
        @param expected_bins             Number of bins; one-to-one matching once all are seen.
        @param alias_max_distance        Largest colour distance for a same-label bin match.
        @param alias_sure_distance       Colour distance for a sure match to a bin of another label.
        @param colour_space              (hue_max, sv_max, min_saturation, dark_value) for ColourFeature.
        @param bin_assoc_radius_m        Detections closer than this belong to the same bin.
        @param bin_memory_hits           A bin's position follows about its last this many
                                         detections: the newest look (usually the closest)
                                         counts most, because only the camera sees a bin
                                         that is lower than the lidar plane.
        @throws ValueError for a non-positive radius or min_hits < 1.
        """
        if assoc_radius_m <= 0 or min_hits < 1 or bin_memory_hits < 1:
            raise ValueError('Invalid tracker parameters')
        self.assoc_radius = assoc_radius_m
        self.min_hits = min_hits
        self.bin_exclusion = bin_exclusion_radius_m
        self.robot_exclusion = robot_exclusion_radius_m
        self.report_period = report_period_s
        self.bin_moved = bin_moved_m
        self.blocks = []
        self.bin_assoc = bin_assoc_radius_m
        self.bin_memory = bin_memory_hits
        self.bins = {}            # 'bin_1', 'bin_2', ... -> Track (one per physical bin)
        self.bin_reported = {}    # block colour -> (x, y) last bin position accepted
        self.expected_bins = expected_bins
        self.alias_max = alias_max_distance    # same hue class: accept up to this
        self.alias_sure = alias_sure_distance  # other class: only if this close
        self.colour_space = colour_space   # (hue_max, sv_max, min_saturation, dark_value)
        # block colour label -> entry sent to the scheduler: the matched physical bin,
        # registered under the block's label (alias_of = that bin's ident)
        self.aliases = {}
        self._counters = {}

    def _new_block_id(self, color):
        self._counters[color] = self._counters.get(color, 0) + 1
        return '%s_%d' % (color.replace(' ', '_'), self._counters[color])

    def near_bin(self, x, y):
        """True if (x, y) is within bin_exclusion_radius_m of any known bin."""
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
            # Bins are told apart by position (two bins may get the same colour label).
            best = None
            for track in self.bins.values():
                d = hypot(x - track.x, y - track.y)
                if d < self.bin_assoc and (best is None or d < best[0]):
                    best = (d, track)
            if best is None:
                ident = 'bin_%d' % (len(self.bins) + 1)
                track = self.bins[ident] = Track(ident, 'bin', color, x, y, last_seen=stamp)
            else:
                track = best[1]
                track.update(x, y, stamp, self.bin_memory)
            self._colour(track, color, hsv)
            track.color = max(track.votes, key=track.votes.get)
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

    def _distance(self, block_id, block_feature, bin_track):
        if block_feature is not None and bin_track.feature is not None:
            return block_feature.distance(bin_track.feature)
        block = next((t for t in self.blocks if t.ident == block_id), None)
        return 0.0 if block is not None and bin_track.color == block.color else 1.0

    def update_aliases(self):
        """Decide which physical bin each block goes to (C4: one bin per colour).

        The bin is reported to the scheduler under the block's colour key, which is the
        block ID (e.g. "hue_021_1"), so the scheduler matches them by name.

        All `expected_bins` seen: one-to-one assignment with the smallest total colour
        difference. Before that: the only bin with the same label, or else the most
        similar bin if it is within `alias_max_distance`.
        """
        bins = [t for t in self.bins.values() if t.hits >= self.min_hits]
        # Each block is matched on its own (key = block ID): two blocks of different
        # colours can still land in one hue class.
        labels = {t.ident: t.feature for t in self.blocks if t.hits >= self.min_hits}
        block_label = {t.ident: t.color for t in self.blocks}
        wanted = {}
        if labels and bins:
            names = sorted(labels)
            if len(bins) >= self.expected_bins and len(names) <= len(bins):
                best = min(permutations(bins, len(names)),
                           key=lambda perm: sum(self._distance(n, labels[n], b)
                                                for n, b in zip(names, perm)))
                wanted = dict(zip(names, best))
            else:
                for n in names:
                    same = [b for b in bins if b.color == block_label[n]]
                    pool = same if same else bins
                    d, b = min(((self._distance(n, labels[n], b), b.ident, b) for b in pool),
                               key=lambda item: item[:2])[0::2]
                    # Not all bins seen yet: commit only to a clear match, otherwise wait
                    # (the robot looks around at the start area until it sees them all).
                    if (len(same) == 1 and d <= self.alias_max) or d <= self.alias_sure:
                        wanted[n] = b
                taken = {}
                for n, b in sorted(wanted.items(), key=lambda nb: self._distance(
                        nb[0], labels[nb[0]], nb[1])):
                    if b.ident in taken:
                        del wanted[n]          # one bin per colour: keep the closer match
                    else:
                        taken[b.ident] = n
        for n, b in wanted.items():
            entry = self.aliases.get(n)
            if entry is None or entry.alias_of != b.ident:
                entry = self.aliases[n] = Track('%s (as %s)' % (b.ident, n), 'bin', n,
                                                b.x, b.y, hits=b.hits,
                                                last_seen=b.last_seen, alias_of=b.ident)
                self.bin_reported.pop(n, None)   # (re)send under this block colour
            entry.x, entry.y, entry.last_seen, entry.hits = b.x, b.y, b.last_seen, b.hits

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
        for color, track in self.aliases.items():
            if track.hits < self.min_hits:
                continue
            last = self.bin_reported.get(color)
            if last is None or hypot(track.x - last[0], track.y - last[1]) > self.bin_moved:
                if track.last_reported is None or now - track.last_reported >= self.report_period:
                    due.append(track)
        return due

    def mark_reported(self, track, now, accepted):
        """Record that `track` was sent at time `now`; remember an accepted bin's position."""
        track.last_reported = now
        if track.kind == 'bin' and accepted:
            self.bin_reported[track.color] = (track.x, track.y)
