"""ZebraCrossing."""

import math
import random
from dataclasses import dataclass

import simulation.groundtruth.road.sections.type as road_section_type
from simulation.groundtruth.geometry import Point, Polygon
from simulation.groundtruth.road.config import Config
from simulation.groundtruth.road.sections import (
    StraightRoad,
    SurfaceMarkingRect,
    TrafficSign,
)


@dataclass
class ZebraCrossing(StraightRoad):
    """Road section representing a zebra crossing (Reg. 5.7, Abb. 9).

    The section spans the pedestrian waiting areas along the road. The zebra
    stripes are centred inside it, so there is a short gap of plain road before
    and after the stripes.

    One crosswalk sign is placed for each driving direction, on the right-hand
    side of that direction. The sign distance is measured from the edge of the
    stripes to the front face of the sign plate.

    Args:
        length (float) = 0.45: length of the section, equal to the length of the
            pedestrian waiting areas along the road.
        stripe_length (float) = 0.4: length of the zebra stripes along the road.
        sign_distance (float) = None: distance of the ego-direction sign from the
            stripes. Randomly chosen inside the regulation interval if None.
        opposite_sign_distance (float) = None: same for the sign of the opposite
            direction.
    """

    TYPE = road_section_type.ZEBRA_CROSSING

    length: float = Config.CROSSWALK_WAITING_AREA_LENGTH
    stripe_length: float = Config.CROSSWALK_STRIPE_LENGTH
    sign_distance: float | None = None
    opposite_sign_distance: float | None = None

    def __post_init__(self):
        if self.stripe_length > self.length:
            raise ValueError(
                f"stripe_length ({self.stripe_length}) must not exceed "
                f"the section length ({self.length})."
            )
        if self.sign_distance is None:
            self.sign_distance = Config.get_crosswalk_sign_dist(random.random())
        if self.opposite_sign_distance is None:
            self.opposite_sign_distance = Config.get_crosswalk_sign_dist(
                random.random()
            )

        self.surface_markings.append(
            SurfaceMarkingRect(
                arc_length=self.length / 2,
                y=0,
                depth=self.stripe_length,
                width=2 * Config.road_width,
                kind=SurfaceMarkingRect.ZEBRA_CROSSING,
            )
        )
        # The sign plate sits on the model's -x side of the pole. Both signs face
        # their approaching car, so the pole is SIGN_PLATE_FRONT_OFFSET closer to
        # the stripes than the plate.
        self.traffic_signs.append(
            TrafficSign(
                kind=TrafficSign.ZEBRA_CROSSING,
                arc_length=self.stripe_start
                - self.sign_distance
                + Config.SIGN_PLATE_FRONT_OFFSET,
                y=-Config.road_width - Config.get_sign_road_padding(),
                angle=0,
                normalize_x=False,
            )
        )
        self.traffic_signs.append(
            TrafficSign(
                kind=TrafficSign.ZEBRA_CROSSING,
                arc_length=self.stripe_end
                + self.opposite_sign_distance
                - Config.SIGN_PLATE_FRONT_OFFSET,
                y=Config.road_width + Config.get_sign_road_padding(),
                angle=math.pi,
                normalize_x=False,
            )
        )
        self.middle_line_marking = self.MISSING_LINE_MARKING
        super().__post_init__()

    @property
    def stripe_start(self) -> float:
        """float: Arc length where the zebra stripes begin."""
        return (self.length - self.stripe_length) / 2

    @property
    def stripe_end(self) -> float:
        """float: Arc length where the zebra stripes end."""
        return self.stripe_start + self.stripe_length

    @property
    def frame(self) -> Polygon:
        """Polygon : Frame of the whole section (waiting-area extent along the road)."""
        poly = Polygon(
            [
                Point(0, -Config.road_width),
                Point(0, Config.road_width),
                Point(self.length, Config.road_width),
                Point(self.length, -Config.road_width),
            ]
        )
        return self.transform * poly

    @property
    def stripes_frame(self) -> Polygon:
        """Polygon : Frame of the zebra stripes."""
        poly = Polygon(
            [
                Point(self.stripe_start, -Config.road_width),
                Point(self.stripe_start, Config.road_width),
                Point(self.stripe_end, Config.road_width),
                Point(self.stripe_end, -Config.road_width),
            ]
        )
        return self.transform * poly
