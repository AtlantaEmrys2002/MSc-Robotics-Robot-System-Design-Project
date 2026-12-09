"""Group HSV colour measurements into colour classes, without knowing the colours in advance.

Perception reports each object's colour as HSV numbers. Blocks and bins must be matched by
colour (C4: one bin per block colour), but the colours are not known before the mission,
so there is no list of names to compare against. Instead:

  * a measurement whose hue is within `hue_tolerance` of an existing class joins it
    (hue is circular: red near 0 and near 180 is the same colour), and the class mean is
    updated;
  * otherwise it starts a new class, labelled by its first hue, e.g. "hue_015";
  * colours with low saturation have no reliable hue, so they are classed by brightness
    as "black", "grey" or "white".

A block is delivered to the bin of the same class; when their classes differ, tracking.py
matches them by colour similarity (ColourFeature below). Hue is used rather than full HSV because
saturation and brightness change much more with lighting and material (a matte bin and a
glossy block of the same colour) than hue does.

Default ranges follow OpenCV: h in [0, 180), s and v in [0, 255].
Pure Python, no ROS.
"""
from math import atan2, cos, pi, sin


class HueClassifier:
    """Online grouping of HSV measurements into colour classes (labels such as 'hue_015').

    Chromatic measurements join the nearest class within hue_tolerance (circular hue);
    low-saturation ones are labelled 'black', 'grey' or 'white' by brightness.
    """
    def __init__(self, hue_max=180.0, sv_max=255.0, hue_tolerance=10.0,
                 min_saturation=60.0, dark_value=50.0, bright_value=200.0):
        """@param hue_max         Hue range (180 for OpenCV).
        @param sv_max          Saturation/value range (255 for OpenCV).
        @param hue_tolerance   Largest hue difference within one class.
        @param min_saturation  Below this saturation the hue is ignored (achromatic colour).
        @param dark_value      Below this value the colour is 'black'.
        @param bright_value    At or above this value an achromatic colour is 'white'.
        @throws ValueError for invalid ranges or tolerance.
        """
        if hue_max <= 0 or sv_max <= 0 or not 0 < hue_tolerance < hue_max / 2:
            raise ValueError('Invalid colour classifier parameters')
        self.hue_max = hue_max
        self.sv_max = sv_max
        self.tol = hue_tolerance
        self.min_s = min_saturation
        self.dark_v = dark_value
        self.bright_v = bright_value
        self.classes = []  # [label, sum_cos, sum_sin, count]

    def _angle(self, h):
        return 2 * pi * (h % self.hue_max) / self.hue_max

    def _distance(self, h1, h2):
        d = abs((h1 - h2) % self.hue_max)
        return min(d, self.hue_max - d)

    def _mean(self, cls):
        a = atan2(cls[2], cls[1]) % (2 * pi)
        return a * self.hue_max / (2 * pi)

    def classify(self, h, s, v):
        """Colour class label for one measurement."""
        if v < self.dark_v:
            return 'black'
        if s < self.min_s:
            return 'white' if v >= self.bright_v else 'grey'
        best = None
        for cls in self.classes:
            d = self._distance(h, self._mean(cls))
            if d <= self.tol and (best is None or d < best[0]):
                best = (d, cls)
        a = self._angle(h)
        if best is None:
            label = 'hue_%03d' % int(round(h % self.hue_max))
            while any(c[0] == label for c in self.classes):
                label += "'"
            self.classes.append([label, cos(a), sin(a), 1])
            return label
        cls = best[1]
        cls[1] += cos(a)
        cls[2] += sin(a)
        cls[3] += 1
        return cls[0]

    def summary(self):
        """Return {class label: mean hue} for all classes seen so far."""
        return {c[0]: round(self._mean(c), 1) for c in self.classes}


class ColourFeature:
    """Running average of one object's colour, for matching blocks to bins.

    Labels from HueClassifier can differ between a block and its bin (a matte bin under
    other light can fall into a neighbouring hue class, or into "grey" instead of
    "white"). Matching uses this average instead: hue as a circular mean for chromatic
    colours, brightness for achromatic ones.

    Like HueClassifier, a sample darker than dark_value has no usable hue even if its
    saturation is high (OpenCV saturation is often high for dark pixels), so it counts
    as achromatic. Otherwise a black block would be matched by a meaningless hue while
    its bin is matched by brightness, and the two would never pair up.
    """

    def __init__(self, hue_max=180.0, sv_max=255.0, min_saturation=60.0, dark_value=50.0):
        """Create an empty colour average for the given HSV ranges.

        @param min_saturation  Below this saturation a sample has no usable hue.
        @param dark_value      Below this value a sample has no usable hue (black).
        """
        self.hue_max, self.sv_max, self.min_s = hue_max, sv_max, min_saturation
        self.dark_v = dark_value
        self.c = self.s_ = 0.0     # sum of cos / sin of hue (chromatic samples)
        self.n_chroma = 0
        self.v_sum = 0.0
        self.n = 0

    def add(self, h, s, v):
        """Add one HSV measurement to the running average."""
        self.n += 1
        self.v_sum += v / self.sv_max
        if s >= self.min_s and v >= self.dark_v:
            a = 2 * pi * (h % self.hue_max) / self.hue_max
            self.c += cos(a)
            self.s_ += sin(a)
            self.n_chroma += 1

    @property
    def chromatic(self):
        """True if more than half of the samples were saturated enough to have a hue."""
        return self.n > 0 and self.n_chroma * 2 > self.n

    @property
    def hue(self):
        """Circular mean hue of the chromatic samples."""
        return (atan2(self.s_, self.c) % (2 * pi)) * self.hue_max / (2 * pi)

    @property
    def value(self):
        """Mean brightness (0-1) of all samples."""
        return self.v_sum / self.n if self.n else 0.0

    def distance(self, other):
        """0 = same colour. Hue difference as a fraction of the half circle for two
        chromatic colours; half the brightness difference for two achromatic ones;
        1.0 between a chromatic and an achromatic colour."""
        if self.n == 0 or other.n == 0:
            return 1.0
        if self.chromatic and other.chromatic:
            d = abs(self.hue - other.hue) % self.hue_max
            return min(d, self.hue_max - d) / (self.hue_max / 2)
        if not self.chromatic and not other.chromatic:
            return 0.5 * abs(self.value - other.value)
        return 1.0

    def merged(self, other):
        """Return a new ColourFeature combining the samples of this one and `other`."""
        out = ColourFeature(self.hue_max, self.sv_max, self.min_s, self.dark_v)
        for f in (self, other):
            out.c += f.c
            out.s_ += f.s_
            out.n_chroma += f.n_chroma
            out.v_sum += f.v_sum
            out.n += f.n
        return out


def colour_name(feature, names, hues, max_distance, unknown='unknown'):
    """Name of the closest chosen colour for a ColourFeature, for display and logs.

    The team chose the block colours (red, green, blue), so a measured hue can be named.
    Used to report blocks and bins under these names (colour_keys.py); the colour
    similarity above is the fallback when a hue is too far from every chosen colour.

    @param feature       ColourFeature (or None).
    @param names, hues   Chosen colour names and their hue centres (same units as hue_max,
                         OpenCV: red 0, green 60, blue 120).
    @param max_distance  Largest hue difference to accept a name.
    @return the name, or `unknown` (also for achromatic or empty features).
    """
    if feature is None or not feature.chromatic or len(names) != len(hues) or not names:
        return unknown
    h, hmax = feature.hue, feature.hue_max
    best = min(zip(names, hues),
               key=lambda nh: min(abs(h - nh[1]) % hmax, hmax - abs(h - nh[1]) % hmax))
    d = abs(h - best[1]) % hmax
    return best[0] if min(d, hmax - d) <= max_distance else unknown
