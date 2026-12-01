import math
import random
import unittest

import simulation.groundtruth.road.sections.type as road_section_type
from simulation.groundtruth.geometry import Point, Polygon, Transform
from simulation.groundtruth.road.config import Config
from simulation.groundtruth.road.sections.zebra_crossing import ZebraCrossing


class ModuleTest(unittest.TestCase):
    def test_zebra_crossing(self):
        TF = Transform([1, 1], 0)
        LENGTH = 2

        zc = ZebraCrossing(length=LENGTH)
        zc.set_transform(TF)
        self.assertEqual(zc.__class__.TYPE, road_section_type.ZEBRA_CROSSING)
        self.assertEqual(
            zc.frame,
            TF
            * Polygon(
                [
                    Point(0, -Config.road_width),
                    Point(0, Config.road_width),
                    Point(LENGTH, Config.road_width),
                    Point(LENGTH, -Config.road_width),
                ]
            ),
        )

    def test_default_dimensions(self):
        """Reg. 5.7 / Abb. 9: 400 mm stripes centred in the 450 mm waiting areas."""
        zc = ZebraCrossing()
        self.assertAlmostEqual(zc.length, 0.45)
        self.assertAlmostEqual(zc.stripe_length, 0.4)
        self.assertAlmostEqual(zc.stripe_start, 0.025)
        self.assertAlmostEqual(zc.stripe_end, 0.425)

        (marking,) = zc.surface_markings
        self.assertAlmostEqual(marking.depth, 0.4)
        self.assertAlmostEqual(marking.center.x, zc.length / 2)

    def test_stripes_longer_than_section_rejected(self):
        with self.assertRaises(ValueError):
            ZebraCrossing(length=0.3, stripe_length=0.4)

    def test_sign_for_each_direction(self):
        for sign_dist, opposite_dist in [(0.3, 0.5), (0.5, 0.3), (0.4, 0.4)]:
            zc = ZebraCrossing(
                sign_distance=sign_dist, opposite_sign_distance=opposite_dist
            )
            ego, opposite = zc.traffic_signs

            # Ego direction: right roadside, plate faces -x, in front of the stripes.
            self.assertAlmostEqual(ego.angle, 0)
            self.assertLess(ego.center.y, -Config.road_width)
            ego_plate = ego.center.x - Config.SIGN_PLATE_FRONT_OFFSET
            self.assertAlmostEqual(zc.stripe_start - ego_plate, sign_dist)

            # Opposite direction: left roadside, plate faces +x, after the stripes.
            self.assertAlmostEqual(opposite.angle, math.pi)
            self.assertGreater(opposite.center.y, Config.road_width)
            opposite_plate = opposite.center.x + Config.SIGN_PLATE_FRONT_OFFSET
            self.assertAlmostEqual(opposite_plate - zc.stripe_end, opposite_dist)

    def test_random_sign_distance_within_interval(self):
        lower, upper = Config.CROSSWALK_SIGN_DISTANCE_INTERVALL
        random.seed("zebra")
        for _ in range(50):
            zc = ZebraCrossing()
            self.assertTrue(lower <= zc.sign_distance <= upper)
            self.assertTrue(lower <= zc.opposite_sign_distance <= upper)


if __name__ == "__main__":
    unittest.main()
