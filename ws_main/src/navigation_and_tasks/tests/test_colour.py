"""HSV colour grouping (colours not known in advance)."""
import unittest

from leo_task_scheduler.colour import ColourFeature, HueClassifier, colour_name


class HueClassifierTests(unittest.TestCase):
    def setUp(self):
        self.c = HueClassifier()  # OpenCV ranges: h 0-180, s/v 0-255

    def test_same_hue_different_lighting_is_one_colour(self):
        block = self.c.classify(14, 210, 220)     # glossy orange block
        bin_ = self.c.classify(17, 150, 160)      # matte orange bin, darker
        self.assertEqual(block, bin_)
        self.assertEqual(block, 'hue_014')

    def test_different_colours_are_different_classes(self):
        labels = {self.c.classify(h, 200, 200) for h in (14, 29, 60, 110, 140)}
        self.assertEqual(len(labels), 5)

    def test_red_wraps_around(self):
        self.assertEqual(self.c.classify(178, 200, 200), self.c.classify(3, 200, 200))

    def test_low_saturation_and_dark_have_no_hue(self):
        self.assertEqual(self.c.classify(90, 20, 240), 'white')
        self.assertEqual(self.c.classify(90, 20, 120), 'grey')
        self.assertEqual(self.c.classify(90, 200, 20), 'black')

    def test_noisy_measurements_stay_in_class(self):
        labels = {self.c.classify(29 + d, 200, 220) for d in (-3, -1, 0, 2, 4, -2, 3)}
        self.assertEqual(len(labels), 1)

    def test_other_ranges(self):
        c = HueClassifier(hue_max=360.0, sv_max=1.0, hue_tolerance=20.0,
                          min_saturation=0.25, dark_value=0.2, bright_value=0.8)
        self.assertEqual(c.classify(355, 0.8, 0.8), c.classify(5, 0.6, 0.5))
        self.assertEqual(c.classify(0, 0.1, 0.9), 'white')

    def test_invalid_parameters(self):
        with self.assertRaises(ValueError):
            HueClassifier(hue_tolerance=100.0)


class ColourNameTests(unittest.TestCase):
    NAMES, HUES = ['red', 'green', 'blue'], [0.0, 60.0, 120.0]

    def name(self, *hsvs):
        f = ColourFeature()
        for hsv in hsvs:
            f.add(*hsv)
        return colour_name(f, self.NAMES, self.HUES, 25.0)

    def test_team_colours(self):
        self.assertEqual(self.name((178, 200, 200), (3, 200, 200)), 'red')   # across the wrap
        self.assertEqual(self.name((63, 150, 150)), 'green')
        self.assertEqual(self.name((114, 160, 160)), 'blue')

    def test_other_or_achromatic_is_unknown(self):
        self.assertEqual(self.name((30, 200, 200)), 'unknown')    # yellow
        self.assertEqual(self.name((60, 10, 200)), 'unknown')     # white
        self.assertEqual(colour_name(None, self.NAMES, self.HUES, 25.0), 'unknown')


if __name__ == '__main__':
    unittest.main()
