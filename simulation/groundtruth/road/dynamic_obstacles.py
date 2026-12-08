"""Helpers for placing generated obstacles on a road."""

import math
import random
from dataclasses import dataclass

from shapely.geometry import Point as ShapelyPoint
from simulation.groundtruth.road.config import Config

MIN_OBSTACLE_SPACING = 1.0
MIN_OBSTACLE_WIDTH = 0.1
MAX_OBSTACLE_WIDTH = 0.4
MIN_OBSTACLE_HEIGHT = 0.1
MAX_OBSTACLE_HEIGHT = 0.24
MIN_OBSTACLE_LENGTH = 0.1
MAX_GENERATED_OBSTACLE_LENGTH = 0.4
ROUTE_SAMPLE_DISTANCE = 0.05
SECTION_END_MARGIN = 0.3

_ORDINARY_SECTION_TYPES = {
    "CubicBezier",
    "LeftCircularArc",
    "QuadraticBezier",
    "RightCircularArc",
    "StraightRoad",
}


@dataclass(frozen=True)
class RoutePoint:
    """A sampled pose and track distance along the road."""

    track_distance: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class ObstaclePlacement:
    """Pose, size, and track position for one generated obstacle."""

    dynamic: bool
    track_distance: float
    x: float
    y: float
    z: float
    yaw: float
    length: float
    width: float
    height: float


def build_road_route(road) -> tuple[RoutePoint, ...]:
    """Sample the full road centerline with right-lane poses."""
    route = []
    for section in road.sections:
        line = section.middle_line
        sample_count = max(1, math.ceil(line.length / ROUTE_SAMPLE_DISTANCE))
        for sample_index in range(sample_count + 1):
            section_distance = line.length * sample_index / sample_count
            pose = line.interpolate_pose(arc_length=section_distance)
            yaw = pose.get_angle()
            track_distance = section.prev_length + section_distance
            point = RoutePoint(
                track_distance=track_distance,
                x=pose.position.x + math.sin(yaw) * Config.road_width / 2,
                y=pose.position.y - math.cos(yaw) * Config.road_width / 2,
                yaw=yaw,
            )
            if route and math.isclose(
                route[-1].track_distance, point.track_distance, abs_tol=1e-8
            ):
                route[-1] = point
            else:
                route.append(point)
    return tuple(route)


def generate_obstacle_placements(
    road,
    static_count: int,
    dynamic_count: int,
    seed: str | None = None,
) -> tuple[ObstaclePlacement, ...]:
    """Generate deterministic, regulation-sized obstacle placements.

    Existing road-authored obstacles are not returned or modified, but their
    projected positions reserve the required along-track spacing.
    """
    _validate_count("static_count", static_count)
    _validate_count("dynamic_count", dynamic_count)
    if static_count + dynamic_count == 0:
        return ()

    rng = random.Random(f"{seed if seed is not None else road._seed}:obstacles")
    eligible_sections = [
        section
        for section in road.sections
        if type(section).__name__ in _ORDINARY_SECTION_TYPES
        and section.middle_line.length > 2 * SECTION_END_MARGIN
    ]
    if not eligible_sections:
        raise ValueError("The road has no eligible sections for generated obstacles")

    reserved = _authored_obstacles(road)
    placements = []
    for dynamic, count in ((False, static_count), (True, dynamic_count)):
        for _ in range(count):
            placement = _sample_placement(
                road,
                eligible_sections,
                reserved,
                dynamic,
                rng,
            )
            if placement is None:
                raise ValueError(
                    "Unable to place requested obstacles with the required "
                    f"{MIN_OBSTACLE_SPACING:g} m spacing"
                )
            placements.append(placement)
            reserved.append((placement.track_distance, placement.length))
    return tuple(placements)


def _validate_count(name: str, count: int) -> None:
    if isinstance(count, bool) or not isinstance(count, int) or count < 0:
        raise ValueError(f"{name} must be a non-negative integer")


def _authored_obstacles(road) -> list[tuple[float, float]]:
    authored = []
    for section in road.sections:
        for obstacle in section.obstacles:
            center = obstacle.center
            section_distance = section.middle_line._linestring.project(
                ShapelyPoint(center.x, center.y)
            )
            authored.append((section.prev_length + section_distance, obstacle.depth))
    return authored


def _sample_placement(road, sections, reserved, dynamic, rng):
    total_length = road.length
    closed = _is_closed(road)
    for _ in range(2000):
        section = rng.choice(sections)
        available_length = section.middle_line.length - 2 * SECTION_END_MARGIN
        section_distance = SECTION_END_MARGIN + rng.random() * available_length
        track_distance = section.prev_length + section_distance
        pose = section.middle_line.interpolate_pose(arc_length=section_distance)
        yaw = pose.get_angle()
        length = rng.uniform(MIN_OBSTACLE_LENGTH, MAX_GENERATED_OBSTACLE_LENGTH)
        width = rng.uniform(MIN_OBSTACLE_WIDTH, MAX_OBSTACLE_WIDTH)
        height = rng.uniform(MIN_OBSTACLE_HEIGHT, MAX_OBSTACLE_HEIGHT)

        if any(
            _track_distance(track_distance, other_distance, total_length, closed)
            < MIN_OBSTACLE_SPACING + (length + other_length) / 2
            for other_distance, other_length in reserved
        ):
            continue

        lateral_offset = (
            -Config.road_width / 2
            if dynamic
            else rng.choice((-Config.road_width / 2, Config.road_width / 2))
        )
        return ObstaclePlacement(
            dynamic=dynamic,
            track_distance=track_distance,
            x=pose.position.x - math.sin(yaw) * lateral_offset,
            y=pose.position.y + math.cos(yaw) * lateral_offset,
            z=height / 2,
            yaw=yaw,
            length=length,
            width=width,
            height=height,
        )
    return None


def _track_distance(first, second, total_length, closed):
    distance = abs(first - second)
    return min(distance, total_length - distance) if closed else distance


def _is_closed(road) -> bool:
    if not road.sections:
        return False
    first = road.sections[0].middle_line.interpolate(0)
    last_section = road.sections[-1]
    last = last_section.middle_line.interpolate(last_section.middle_line.length)
    return math.hypot(first.x - last.x, first.y - last.y) < 0.05
