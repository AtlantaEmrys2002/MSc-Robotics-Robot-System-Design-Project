"""Which colour key a block or bin is reported to the scheduler under (ROS-independent).

The team chose the colours (red, green, blue), so blocks and bins are normally paired by
colour name: a red block goes to the bin registered as "red". The scheduler gets each bin
under its name as soon as the bin is confirmed (the start-up survey waits for them).

Fallback (colour similarity, tracking.update_aliases) when a name cannot be trusted, e.g.
under unusual lighting:
  * a block whose colour cannot be named is submitted under its own track ID, and the bin
    most similar in colour is registered under that ID;
  * a block whose similarity-matched bin is CLOSER in colour to it than the bin registered
    under its name (e.g. an orange block named "red" next to an orange bin) is treated the
    same. A similarity match that is not closer is ignored: the one-to-one assignment can
    hand a far bin to a block (e.g. a duplicate track of the blue block gets the red bin),
    and the name is the better guide then;
  * a named block whose colour has no named bin (the bin's colour was not recognised) gets
    its most similar bin registered under the block's name.
A block's key is fixed when it is first reported, because the scheduler keeps the first.

Used by perception_bridge.py and by the offline mission tests. Pure Python, no ROS.
"""
from math import hypot

from .colour import colour_name

UNKNOWN = 'unknown'


class ColourKeys:
    """Colour names of tracks and the scheduler key to report each one under."""

    def __init__(self, names=('red', 'green', 'blue'), hues=(0.0, 60.0, 120.0),
                 tolerance=25.0, refresh_m=0.02):
        """@param names, hues  Chosen colour names and hue centres (OpenCV: 0 / 60 / 120).
        @param tolerance     Largest hue difference to accept a name.
        @param refresh_m     Register a bin again when its position changed by this much
                             (the scheduler uses the newest position for the drop).
        @throws ValueError if names and hues differ in length.
        """
        if len(names) != len(hues):
            raise ValueError('colour names and hues must have the same length')
        self.names = list(names)
        self.hues = [float(h) for h in hues]
        self.tolerance = float(tolerance)
        self.refresh = float(refresh_m)
        self.registered = {}   # colour name -> (bin ident, x, y) accepted by the scheduler
        self.block_keys = {}   # block ID -> key it was first reported under

    def name_of(self, tracker, track):
        """Colour name of a track (red / green / blue / unknown); an alias uses its bin's."""
        if track is None:
            return UNKNOWN
        source = tracker.bins.get(getattr(track, 'alias_of', ''), track)
        return colour_name(getattr(source, 'feature', None), self.names, self.hues,
                           self.tolerance, UNKNOWN)

    def named_bins(self, tracker):
        """({name: bin track}, [unnamed bin tracks], [names seen on more than one bin]).

        Only confirmed bins (min_hits). If two bins get the same name, the one seen most
        often is used.
        """
        best, unnamed, doubled = {}, [], []
        for track in tracker.bins.values():
            if track.hits < tracker.min_hits:
                continue
            name = self.name_of(tracker, track)
            if name == UNKNOWN:
                unnamed.append(track)
                continue
            if name in best:
                doubled.append(name)
                if track.hits <= best[name].hits:
                    continue
            best[name] = track
        return best, unnamed, doubled

    def bins_to_register(self, tracker):
        """[(name, bin track)] of named bins not yet registered, or moved since."""
        out = []
        for name, track in self.named_bins(tracker)[0].items():
            done = self.registered.get(name)
            if done is not None and done[0] == track.ident and \
                    hypot(track.x - done[1], track.y - done[2]) <= self.refresh:
                continue
            out.append((name, track))
        return out

    def accepted(self, name, track):
        """The scheduler accepted `track` as the `name` bin."""
        self.registered[name] = (track.ident, track.x, track.y)

    def block_key(self, tracker, block):
        """Key for a block (fixed after the first call): its colour name if it can be
        trusted, otherwise its track ID (similarity fallback)."""
        if block.ident in self.block_keys:
            return self.block_keys[block.ident]
        key = name = self.name_of(tracker, block)
        if name == UNKNOWN:
            key = block.ident
        elif self.similarity_is_closer(tracker, block, name):
            key = block.ident
        self.block_keys[block.ident] = key
        return key

    def similarity_is_closer(self, tracker, block, name):
        """True if the block's similarity-matched bin is a different bin than the one named
        `name` and clearly closer in colour to the block (by more than 0.05, i.e. about 5
        OpenCV hue units). Without a named bin, a similarity match that differs in name
        counts as closer only if its own name is unknown or differs from `name`."""
        alias = tracker.aliases.get(block.ident)
        feature = getattr(block, 'feature', None)
        if alias is None or feature is None:
            return False
        alias_bin = tracker.bins.get(alias.alias_of)
        named = self.registered.get(name)
        named_bin = tracker.bins.get(named[0]) if named else None
        if named_bin is None:
            named_bin = self.named_bins(tracker)[0].get(name)
        if alias_bin is None or (named_bin is not None and alias_bin.ident == named_bin.ident):
            return False
        if named_bin is None or getattr(named_bin, 'feature', None) is None:
            return self.name_of(tracker, alias_bin) not in (name,)
        d_alias = feature.distance(alias_bin.feature) if alias_bin.feature else 1.0
        return d_alias + 0.05 < feature.distance(named_bin.feature)

    def key_for(self, tracker, track):
        """Scheduler key for a track from tracker.due_reports(), or None to skip it.

        Block: block_key(). Similarity-matched bin (an alias whose color is a block ID):
        the block's key; skipped if that key is a colour name whose bin is registered.
        """
        if track.kind == 'block':
            return self.block_key(tracker, track)
        block = next((t for t in tracker.blocks if t.ident == track.color), None)
        if block is None:
            return track.color
        key = self.block_key(tracker, block)
        if key == block.ident:
            return key
        return None if key in self.registered else key
