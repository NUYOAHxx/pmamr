import math
import unittest

from preview.geometry import clearance, hull, summarize, swept_segment, transform


class PreviewGeometryTests(unittest.TestCase):
    box = [(.405, .255), (-.405, .255), (-.405, -.255), (.405, -.255)]

    def test_translation(self):
        end = transform((1, .1, 0), self.box)
        sweep = swept_segment(self.box, end, 1.01, 0, .48)
        self.assertEqual(len(sweep), 6)
        self.assertAlmostEqual(clearance(sweep, 1)["left_m"], .145)
        self.assertAlmostEqual(clearance(sweep, 1)["right_m"], .245)
        self.assertEqual(hull(self.box * 2), hull(self.box))

    def test_rotation_hazard_between_clear_samples(self):
        radius = math.hypot(.405, .255)
        end = transform((0, 0, math.pi/2), self.box)
        sweep = swept_segment(self.box, end, 0, math.pi/2, radius)
        result = summarize([dict(body=self.box, sweep=self.box, t_s=0),
                            dict(body=end, sweep=sweep, t_s=1)], .9)
        self.assertFalse(result["sample_contact"])
        self.assertLessEqual(result["clearance_lower_m"], .45-radius)
        self.assertEqual(result["interval_s"], [0, 1])

    def test_offset_arc_cover(self):
        points = transform((.1, -.2, .3), self.box)
        radius = max(math.hypot(*p) for p in points)

        def at(angle):
            return transform((math.sin(angle), 1-math.cos(angle), angle), points)

        segment = swept_segment(at(0), at(.2), .2, .2, radius)
        for i in range(101):
            for x, y in at(i*.002):
                for (a, b), (c, d) in zip(segment, segment[1:] + segment[:1]):
                    self.assertGreaterEqual((c-a)*(y-b)-(d-b)*(x-a), -1e-12)

    def test_touch_and_invalid_width(self):
        self.assertEqual(clearance(self.box, .51)["left_m"], 0)
        for width in [0, -1, math.nan, math.inf]:
            with self.assertRaises(ValueError):
                clearance(self.box, width)
