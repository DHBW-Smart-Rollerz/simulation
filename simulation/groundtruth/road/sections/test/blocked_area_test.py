import math
import unittest

import simulation.groundtruth.road.sections.type as road_section_type
from simulation.groundtruth.geometry import Point, Polygon, Transform
from simulation.groundtruth.road.config import Config
from simulation.groundtruth.road.sections.blocked_area import BlockedArea


class ModuleTest(unittest.TestCase):
    def test_blocked_area(self):
        TF = Transform([1, 1], 0)
        LENGTH = 1.8
        WIDTH = 0.3
        OPENING_ANGLE = math.radians(60)

        ba = BlockedArea(length=LENGTH, width=WIDTH)
        ba.set_transform(TF)
        self.assertEqual(ba.__class__.TYPE, road_section_type.BLOCKED_AREA)
        inset = WIDTH / math.tan(OPENING_ANGLE)
        self.assertEqual(
            ba.frame,
            TF
            * Polygon(
                [
                    Point(0, -Config.road_width),
                    Point(inset, -Config.road_width + WIDTH),
                    Point(LENGTH - inset, -Config.road_width + WIDTH),
                    Point(LENGTH, -Config.road_width),
                ]
            ),
        )

    def test_blocked_area_left(self):
        TF = Transform([1, 1], 0)
        LENGTH = 1.8
        WIDTH = 0.3
        OPENING_ANGLE = math.radians(60)

        ba = BlockedArea(length=LENGTH, width=WIDTH, side=BlockedArea.LEFT)
        ba.set_transform(TF)
        inset = WIDTH / math.tan(OPENING_ANGLE)
        # Right-lane variant rotated by 180 degrees around the section centre.
        expected = TF * Polygon(
            [
                Point(LENGTH, Config.road_width),
                Point(LENGTH - inset, Config.road_width - WIDTH),
                Point(inset, Config.road_width - WIDTH),
                Point(0, Config.road_width),
            ]
        )
        for actual_p, expected_p in zip(
            ba.frame.get_points(), expected.get_points(), strict=True
        ):
            self.assertAlmostEqual(actual_p.x, expected_p.x)
            self.assertAlmostEqual(actual_p.y, expected_p.y)
        sign = ba.traffic_signs[0]
        self.assertAlmostEqual(sign.angle, math.pi)

    def test_blocked_area_max_length(self):
        BlockedArea(length=Config.BARRED_AREA_MAX_LENGTH)
        with self.assertRaises(ValueError):
            BlockedArea(length=Config.BARRED_AREA_MAX_LENGTH + 0.01)

    def test_blocked_area_invalid_side(self):
        with self.assertRaises(ValueError):
            BlockedArea(side=2)


if __name__ == "__main__":
    unittest.main()
