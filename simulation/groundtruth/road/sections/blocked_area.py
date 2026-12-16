"""BlockedArea."""

import math
from dataclasses import dataclass

import simulation.groundtruth.road.sections.type as road_section_type
from simulation.groundtruth.geometry import Point, Polygon
from simulation.groundtruth.road.config import Config
from simulation.groundtruth.road.sections import (
    StraightRoad,
    SurfaceMarkingPoly,
    TrafficSign,
)


@dataclass
class BlockedArea(StraightRoad):
    """Road section representing a blocked area (barred area, Reg. 5.6).

    A blocked area in the left lane is the right-lane variant rotated by 180°
    around the section's centre, so it looks identical from the oncoming
    direction. This includes the oncoming-traffic sign.

    Args:
        width (float) = 0.2: width of the blocked area, starting from the lane
            boundary it is attached to.
        side (int) = BlockedArea.RIGHT: lane boundary the blocked area is attached to.
    """

    TYPE = road_section_type.BLOCKED_AREA

    RIGHT = 0
    """Possible value for :attr:`side`. Attached to the right lane boundary."""
    LEFT = 1
    """Possible value for :attr:`side`. Attached to the left lane boundary."""

    width: float = 0.2
    side: int = RIGHT
    _opening_angle: float = math.radians(60)

    def __post_init__(self):
        super().__post_init__()

        if self.length > Config.BARRED_AREA_MAX_LENGTH:
            raise ValueError(
                f"length ({self.length}) of a blocked area must not exceed "
                f"{Config.BARRED_AREA_MAX_LENGTH} m (Reg. 5.6)."
            )
        if self.side not in (BlockedArea.RIGHT, BlockedArea.LEFT):
            raise ValueError(
                f"side ({self.side}) must be BlockedArea.RIGHT or BlockedArea.LEFT."
            )

        self.surface_markings += [
            SurfaceMarkingPoly(
                _frame=self._poly,
                kind=SurfaceMarkingPoly.BLOCKED_AREA,
                normalize_x=False,
            )
        ]
        self.traffic_signs.append(
            TrafficSign(
                TrafficSign.ONCOMING_TRAFFIC,
                *self._oriented(Point(-0.4, -Config.road_width - 0.1)).xy,
                angle=0 if self.side == BlockedArea.RIGHT else math.pi,
                normalize_x=False,
            )
        )

    def _oriented(self, point: Point) -> Point:
        """Map a point given for the right-lane variant onto :attr:`side`.

        Args:
            point: Point in section coordinates of the right-lane variant.

        Returns:
            The point itself for the right side, otherwise the point rotated
            by 180° around the section's centre.
        """
        if self.side == BlockedArea.RIGHT:
            return point
        return Point(self.length - point.x, -point.y)

    @property
    def frame(self) -> Polygon:
        """Polygon: Frame of the blocked area surface marking.

        It has the shape of a symmetrical trapezoid.
        """
        return self.transform * self._poly

    @property
    def _poly(self) -> Polygon:
        opening_x = self.width / math.tan(self._opening_angle)
        return Polygon(
            [
                self._oriented(p)
                for p in (
                    Point(0, -Config.road_width),
                    Point(opening_x, -Config.road_width + self.width),
                    Point(self.length - opening_x, -Config.road_width + self.width),
                    Point(self.length, -Config.road_width),
                )
            ]
        )
