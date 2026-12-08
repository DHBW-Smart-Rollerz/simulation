"""Helpers for placing generated obstacles on a road."""

import math
import random
from bisect import bisect_right
from dataclasses import dataclass

from shapely.geometry import Point as ShapelyPoint
from simulation.groundtruth.road.config import Config
from simulation.groundtruth.road.sections import ParkingObstacle

MIN_OBSTACLE_SPACING = 1.0
MIN_OBSTACLE_WIDTH = 0.1
MAX_OBSTACLE_WIDTH = 0.4
MIN_OBSTACLE_HEIGHT = 0.1
MAX_OBSTACLE_HEIGHT = 0.24
MIN_OBSTACLE_LENGTH = 0.1
MAX_GENERATED_OBSTACLE_LENGTH = 0.4
ROUTE_SAMPLE_DISTANCE = 0.05
SECTION_END_MARGIN = 0.3
MAX_DYNAMIC_OBSTACLE_SPEED = 0.6
MIN_TEMPORARY_STOP_INTERVAL = 15.0
MAX_TEMPORARY_STOP_INTERVAL = 35.0
MIN_TEMPORARY_STOP_DURATION = 2.0
MAX_TEMPORARY_STOP_DURATION = 5.0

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
    right_lane: bool
    speed: float = MAX_DYNAMIC_OBSTACLE_SPEED
    pause_interval: float = 25.0
    pause_duration: float = 4.0
    pause_phase: float = 0.0


@dataclass
class _DynamicState:
    name: str
    placement: ObstaclePlacement
    progress: float = 0.0


def build_road_route(road) -> tuple[RoutePoint, ...]:
    """Sample the full road centerline with right-lane poses."""
    route = []
    for section in road.sections:
        line = section.middle_line
        sample_count = max(1, math.ceil(line.length / ROUTE_SAMPLE_DISTANCE))
        for sample_index in range(sample_count + 1):
            section_distance = min(
                line.length, line.length * sample_index / sample_count
            )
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
    randomize_dynamic_start: bool = False,
    reserved_obstacle_ids: set[int] | None = None,
) -> tuple[ObstaclePlacement, ...]:
    """Generate deterministic, regulation-sized obstacle placements.

    Existing road-authored obstacles are not returned or modified, but their
    projected positions reserve the required along-track spacing.
    """
    _validate_count("static_count", static_count)
    _validate_count("dynamic_count", dynamic_count)
    if static_count + dynamic_count == 0:
        return ()

    base_seed = f"{seed if seed is not None else road._seed}:obstacles"
    static_rng = random.Random(f"{base_seed}:static")
    dynamic_rng = (
        random.Random()
        if randomize_dynamic_start and seed is None
        else random.Random(f"{base_seed}:dynamic")
    )
    eligible_sections = [
        section
        for section in road.sections
        if type(section).__name__ in _ORDINARY_SECTION_TYPES
        and section.middle_line.length > 2 * SECTION_END_MARGIN
    ]
    if not eligible_sections:
        raise ValueError("The road has no eligible sections for generated obstacles")

    reserved = _authored_obstacles(road, reserved_obstacle_ids)
    placements = []
    for dynamic, count, rng in (
        (False, static_count, static_rng),
        (True, dynamic_count, dynamic_rng),
    ):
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


def select_authored_obstacles(road, static_count: int):
    """Keep parking obstacles and use authored road obstacles toward the count."""
    _validate_count("static_count", static_count)
    parking_obstacles = []
    road_obstacles = []
    for section in road.sections:
        for obstacle in section.obstacles:
            target = (
                parking_obstacles
                if isinstance(obstacle, ParkingObstacle)
                else road_obstacles
            )
            target.append((section, obstacle))

    selected_road_obstacles = road_obstacles[:static_count]
    generated_count = max(0, static_count - len(selected_road_obstacles))
    return parking_obstacles + selected_road_obstacles, generated_count


def _validate_count(name: str, count: int) -> None:
    if isinstance(count, bool) or not isinstance(count, int) or count < 0:
        raise ValueError(f"{name} must be a non-negative integer")


def _authored_obstacles(road, obstacle_ids=None) -> list[tuple[float, float]]:
    authored = []
    for section in road.sections:
        for obstacle in section.obstacles:
            if obstacle_ids is not None and id(obstacle) not in obstacle_ids:
                continue
            center = obstacle.center
            section_distance = section.middle_line._linestring.project(
                ShapelyPoint(center.x, center.y)
            )
            authored.append((section.prev_length + section_distance, obstacle.depth))
    return authored


def _sample_placement(road, sections, reserved, dynamic, rng):
    total_length = road.length
    closed = _is_closed(road)
    section_spans = [
        section.middle_line.length - 2 * SECTION_END_MARGIN for section in sections
    ]
    available_length = sum(section_spans)
    for _ in range(2000):
        track_offset = rng.random() * available_length
        for section, section_span in zip(sections, section_spans, strict=True):
            if track_offset < section_span:
                section_distance = SECTION_END_MARGIN + track_offset
                break
            track_offset -= section_span
        else:
            section = sections[-1]
            section_distance = section.middle_line.length - SECTION_END_MARGIN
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

        right_lane = dynamic or rng.choice((True, False))
        lateral_offset = -Config.road_width / 2 if right_lane else Config.road_width / 2
        pause_interval = (
            rng.uniform(MIN_TEMPORARY_STOP_INTERVAL, MAX_TEMPORARY_STOP_INTERVAL)
            if dynamic
            else 0.0
        )
        pause_duration = (
            rng.uniform(MIN_TEMPORARY_STOP_DURATION, MAX_TEMPORARY_STOP_DURATION)
            if dynamic
            else 0.0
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
            right_lane=right_lane,
            speed=MAX_DYNAMIC_OBSTACLE_SPEED if dynamic else 0.0,
            pause_interval=pause_interval,
            pause_duration=pause_duration,
            pause_phase=rng.uniform(0.0, pause_interval) if dynamic else 0.0,
        )
    return None


class DynamicObstacleController:
    """Advance dynamic obstacles along the right lane using simulation time."""

    def __init__(self, road, placements, names, authored_obstacle_ids=None):
        self.route = build_road_route(road)
        self.route_distances = [point.track_distance for point in self.route]
        self.route_length = road.length
        self.closed = _is_closed(road)
        self.last_time = None
        self.states = [
            _DynamicState(name, placement)
            for name, placement in zip(
                names,
                (placement for placement in placements if placement.dynamic),
                strict=True,
            )
        ]
        self.states.sort(key=lambda state: state.placement.track_distance)
        self.static_blockers = self._static_blockers(
            road, placements, authored_obstacle_ids
        )

    def advance(self, sim_time: float) -> dict[str, RoutePoint]:
        """Advance models by at most their configured speed for elapsed sim time."""
        if self.last_time is None:
            self.last_time = sim_time
            return {}
        elapsed = max(0.0, sim_time - self.last_time)
        self.last_time = sim_time
        if elapsed == 0.0:
            return {}

        candidates = {}
        for state in self.states:
            old_time = self.last_time - elapsed
            old_motion_time = self._motion_time(state.placement, old_time)
            new_motion_time = self._motion_time(state.placement, sim_time)
            candidates[state.name] = state.progress + state.placement.speed * max(
                0.0, new_motion_time - old_motion_time
            )

        for index in range(len(self.states) - 1, -1, -1):
            state = self.states[index]
            progress = candidates[state.name]
            progress = min(progress, self._progress_before_static(state, progress))
            if len(self.states) > 1 and (index < len(self.states) - 1 or self.closed):
                leader = self.states[(index + 1) % len(self.states)]
                leader_progress = leader.progress
                if self.closed and index == len(self.states) - 1:
                    leader_progress += self.route_length
                safe_gap = (
                    MIN_OBSTACLE_SPACING
                    + (state.placement.length + leader.placement.length) / 2
                )
                max_progress = (
                    leader.placement.track_distance
                    + leader_progress
                    - state.placement.track_distance
                    - safe_gap
                )
                progress = min(progress, max(state.progress, max_progress))
            state.progress = max(state.progress, progress)

        return {
            state.name: self._point_at(self._route_distance(state))
            for state in self.states
        }

    @staticmethod
    def _motion_time(placement, sim_time):
        shifted = max(0.0, sim_time + placement.pause_phase)
        completed_periods = math.floor(shifted / placement.pause_interval)
        period_time = shifted % placement.pause_interval
        return completed_periods * (
            placement.pause_interval - placement.pause_duration
        ) + max(0.0, period_time - placement.pause_duration)

    def _progress_before_static(self, state, candidate_progress):
        start = state.placement.track_distance
        current_distance = start + state.progress
        safe_gap = MIN_OBSTACLE_SPACING + state.placement.length / 2
        maximum_progress = candidate_progress
        for blocker_distance, blocker_half_length in self.static_blockers:
            if self.closed:
                laps = math.floor(
                    (current_distance - blocker_distance) / self.route_length
                )
                blocker_ahead = blocker_distance + max(0, laps) * self.route_length
                if blocker_ahead < current_distance:
                    blocker_ahead += self.route_length
            else:
                blocker_ahead = blocker_distance
                if blocker_ahead < current_distance:
                    continue
            maximum_progress = min(
                maximum_progress,
                max(
                    state.progress,
                    blocker_ahead - safe_gap - blocker_half_length - start,
                ),
            )
        if not self.closed:
            maximum_progress = min(maximum_progress, self.route_length - start)
        return maximum_progress

    def _route_distance(self, state):
        distance = state.placement.track_distance + state.progress
        if self.closed:
            return distance % self.route_length
        return min(distance, self.route_length)

    def _point_at(self, distance):
        index = bisect_right(self.route_distances, distance)
        if index == 0:
            return self.route[0]
        if index >= len(self.route):
            return self.route[-1]
        previous = self.route[index - 1]
        following = self.route[index]
        fraction = (distance - previous.track_distance) / (
            following.track_distance - previous.track_distance
        )
        yaw_delta = math.remainder(following.yaw - previous.yaw, 2 * math.pi)
        return RoutePoint(
            track_distance=distance,
            x=previous.x + fraction * (following.x - previous.x),
            y=previous.y + fraction * (following.y - previous.y),
            yaw=previous.yaw + fraction * yaw_delta,
        )

    @staticmethod
    def _static_blockers(road, placements, authored_obstacle_ids=None):
        blockers = [
            (placement.track_distance, placement.length / 2)
            for placement in placements
            if not placement.dynamic and placement.right_lane
        ]
        for section in road.sections:
            for obstacle in section.obstacles:
                if (
                    authored_obstacle_ids is not None
                    and id(obstacle) not in authored_obstacle_ids
                ):
                    continue
                distance, half_length, right_lane = _obstacle_track_position(
                    section, obstacle
                )
                if right_lane:
                    blockers.append((distance, half_length))
        return blockers


def _obstacle_track_position(section, obstacle):
    center = obstacle.center
    line = section.middle_line
    section_distance = line._linestring.project(ShapelyPoint(center.x, center.y))
    road_pose = line.interpolate_pose(arc_length=section_distance)
    yaw = road_pose.get_angle()
    right_offset = (center.x - road_pose.position.x) * math.sin(yaw) - (
        center.y - road_pose.position.y
    ) * math.cos(yaw)
    angle_delta = obstacle.orientation - yaw
    half_width = (
        obstacle.width * abs(math.cos(angle_delta))
        + obstacle.depth * abs(math.sin(angle_delta))
    ) / 2
    intersects_right_lane = (
        right_offset + half_width >= 0
        and right_offset - half_width <= Config.road_width
    )
    return (
        section.prev_length + section_distance,
        obstacle.depth / 2,
        intersects_right_lane,
    )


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
