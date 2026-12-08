from dataclasses import replace

import numpy as np
import pytest
from shapely.geometry import Point as ShapelyPoint
from simulation.groundtruth.road.dynamic_obstacles import (
    MAX_DYNAMIC_OBSTACLE_SPEED,
    MAX_OBSTACLE_HEIGHT,
    MAX_OBSTACLE_WIDTH,
    MAX_TEMPORARY_STOP_INTERVAL,
    MIN_OBSTACLE_HEIGHT,
    MIN_OBSTACLE_SPACING,
    MIN_OBSTACLE_WIDTH,
    MIN_TEMPORARY_STOP_INTERVAL,
    DynamicObstacleController,
    ObstaclePlacement,
    build_road_route,
    generate_obstacle_placements,
    select_authored_obstacles,
)
from simulation.groundtruth.road.renderer.obstacle import generate_sdf_model
from simulation.groundtruth.road.sections import (
    ParkingObstacle,
    StaticObstacle,
    StraightRoad,
)


class RoadFixture:
    def __init__(self):
        self.sections = []
        self.length = 0.0
        self._seed = "test-seed"

    def append(self, section):
        section.prev_length = self.length
        self.sections.append(section)
        self.length += section.middle_line.length


def make_road(length=10.0):
    road = RoadFixture()
    road.append(StraightRoad(length=length))
    road._seed = "test-seed"
    return road


def test_generated_counts_and_placements_are_deterministic():
    first = generate_obstacle_placements(make_road(), 2, 2)
    second = generate_obstacle_placements(make_road(), 2, 2)

    assert first == second
    assert sum(not obstacle.dynamic for obstacle in first) == 2
    assert sum(obstacle.dynamic for obstacle in first) == 2


def test_dynamic_obstacles_start_in_right_lane():
    road = make_road()
    placements = generate_obstacle_placements(road, 0, 1)

    assert placements[0].x == pytest.approx(placements[0].track_distance)
    assert placements[0].y == pytest.approx(-0.2)


def test_placements_respect_dimensions_and_edge_spacing():
    road = make_road()
    placements = generate_obstacle_placements(road, 2, 2)

    for obstacle in placements:
        assert MIN_OBSTACLE_WIDTH <= obstacle.width <= MAX_OBSTACLE_WIDTH
        assert MIN_OBSTACLE_HEIGHT <= obstacle.height <= MAX_OBSTACLE_HEIGHT
        assert obstacle.length >= 0.1

    for index, first in enumerate(placements):
        for second in placements[index + 1 :]:
            required_distance = (
                MIN_OBSTACLE_SPACING + (first.length + second.length) / 2
            )
            assert (
                abs(first.track_distance - second.track_distance) >= required_distance
            )


def test_generated_placements_keep_spacing_from_authored_obstacles():
    obstacle = StaticObstacle(arc_length=5.0, y=-0.2, width=0.2, depth=0.2)
    road = RoadFixture()
    road.append(StraightRoad(length=10.0, obstacles=[obstacle]))
    placements = generate_obstacle_placements(road, 2, 0)
    authored_distance = road.sections[0].middle_line._linestring.project(
        ShapelyPoint(obstacle.center.x, obstacle.center.y)
    )

    for placement in placements:
        required_distance = (
            MIN_OBSTACLE_SPACING + (placement.length + obstacle.depth) / 2
        )
        assert abs(placement.track_distance - authored_distance) >= required_distance


@pytest.mark.parametrize("count", [-1, 1.5, True])
def test_invalid_counts_are_rejected(count):
    with pytest.raises(ValueError, match="non-negative integer"):
        generate_obstacle_placements(make_road(), count, 0)


def test_route_samples_right_lane_and_full_track():
    road = make_road(length=0.95)
    route = build_road_route(road)

    assert route[0].y == pytest.approx(-0.2)
    assert route[-1].track_distance == pytest.approx(road.length)
    assert all(point.yaw == pytest.approx(0.0) for point in route)


def test_motion_obeys_speed_limit_and_temporary_stop():
    road = make_road()
    placement = replace(
        generate_obstacle_placements(road, 0, 1)[0],
        track_distance=1.0,
        speed=MAX_DYNAMIC_OBSTACLE_SPEED,
        pause_interval=25.0,
        pause_duration=4.0,
        pause_phase=0.0,
    )
    controller = DynamicObstacleController(road, [placement], ["dynamic_0"])

    assert controller.advance(0.0) == {}
    paused = controller.advance(2.0)["dynamic_0"]
    assert paused.track_distance == pytest.approx(placement.track_distance)

    moving = controller.advance(7.0)["dynamic_0"]
    assert (
        moving.track_distance - paused.track_distance
        <= MAX_DYNAMIC_OBSTACLE_SPEED * 5.0
    )
    assert moving.track_distance - paused.track_distance == pytest.approx(1.8)


def test_motion_stops_before_right_lane_static_obstacle():
    road = make_road()
    dynamic = ObstaclePlacement(
        dynamic=True,
        track_distance=1.0,
        x=1.0,
        y=-0.2,
        z=0.1,
        yaw=0.0,
        length=0.2,
        width=0.2,
        height=0.2,
        right_lane=True,
        speed=0.6,
        pause_phase=0.0,
    )
    static = ObstaclePlacement(
        dynamic=False,
        track_distance=3.0,
        x=3.0,
        y=-0.2,
        z=0.1,
        yaw=0.0,
        length=0.2,
        width=0.2,
        height=0.2,
        right_lane=True,
    )
    controller = DynamicObstacleController(road, [dynamic, static], ["dynamic_0"])

    controller.advance(0.0)
    stopped = controller.advance(20.0)["dynamic_0"]

    assert stopped.track_distance == pytest.approx(1.8)


def test_motion_keeps_dynamic_obstacles_in_headway():
    road = make_road()
    first = ObstaclePlacement(
        dynamic=True,
        track_distance=1.0,
        x=1.0,
        y=-0.2,
        z=0.1,
        yaw=0.0,
        length=0.2,
        width=0.2,
        height=0.2,
        right_lane=True,
        speed=0.6,
        pause_phase=0.0,
    )
    second = replace(first, track_distance=2.2, pause_phase=0.0)
    controller = DynamicObstacleController(
        road, [first, second], ["dynamic_0", "dynamic_1"]
    )

    controller.advance(0.0)
    positions = controller.advance(2.0)

    assert (
        positions["dynamic_1"].track_distance - positions["dynamic_0"].track_distance
        >= 1.2
    )


def test_motion_ignores_authored_obstacles_that_were_not_spawned():
    obstacle = StaticObstacle(arc_length=3.0, y=-0.2, width=0.2, depth=0.2)
    road = RoadFixture()
    road.append(StraightRoad(length=10.0, obstacles=[obstacle]))
    dynamic = ObstaclePlacement(
        dynamic=True,
        track_distance=1.0,
        x=1.0,
        y=-0.2,
        z=0.1,
        yaw=0.0,
        length=0.2,
        width=0.2,
        height=0.2,
        right_lane=True,
        speed=0.6,
        pause_phase=0.0,
    )
    controller = DynamicObstacleController(
        road,
        [dynamic],
        ["dynamic_0"],
        authored_obstacle_ids=set(),
    )

    controller.advance(0.0)
    moved = controller.advance(10.0)["dynamic_0"]

    assert moved.track_distance > 3.0


def test_obstacle_sdf_distinguishes_static_and_dynamic_models():
    obstacle_size = np.array([0.2, 0.2, 0.2])
    static_sdf = generate_sdf_model(obstacle_size)
    dynamic_sdf = generate_sdf_model(obstacle_size, is_static=False)

    assert "<static>true</static>" in static_sdf
    assert "<static>true</static>" not in dynamic_sdf
    assert "<collision name='collision'>" in dynamic_sdf


def test_zero_static_count_keeps_only_parking_obstacles():
    road_obstacle = StaticObstacle(arc_length=2.0, y=-0.2, width=0.2, depth=0.2)
    parking_obstacle = ParkingObstacle(x=0.2, y=-0.15, width=0.15, depth=0.15)
    road = RoadFixture()
    road.append(StraightRoad(length=5.0, obstacles=[road_obstacle, parking_obstacle]))

    selected, generated_count = select_authored_obstacles(road, 0)

    assert [obstacle for _, obstacle in selected] == [parking_obstacle]
    assert generated_count == 0


def test_authored_static_obstacles_count_toward_requested_total():
    road_obstacle = StaticObstacle(arc_length=2.0, y=-0.2, width=0.2, depth=0.2)
    parking_obstacle = ParkingObstacle(x=0.2, y=-0.15, width=0.15, depth=0.15)
    road = RoadFixture()
    road.append(StraightRoad(length=5.0, obstacles=[road_obstacle, parking_obstacle]))

    selected, generated_count = select_authored_obstacles(road, 1)

    assert {id(obstacle) for _, obstacle in selected} == {
        id(road_obstacle),
        id(parking_obstacle),
    }
    assert generated_count == 0

    _, generated_count = select_authored_obstacles(road, 2)
    assert generated_count == 1


def test_randomized_dynamic_start_varies_across_runs():
    first = generate_obstacle_placements(
        make_road(), 0, 1, randomize_dynamic_start=True
    )[0]
    second = generate_obstacle_placements(
        make_road(), 0, 1, randomize_dynamic_start=True
    )[0]

    assert first.track_distance != second.track_distance


def test_dynamic_speed_is_fixed_and_pause_intervals_are_randomized():
    placements = generate_obstacle_placements(
        make_road(), 0, 3, randomize_dynamic_start=False
    )
    dynamic_obstacles = [placement for placement in placements if placement.dynamic]
    pause_intervals = {placement.pause_interval for placement in dynamic_obstacles}

    assert all(
        placement.speed == MAX_DYNAMIC_OBSTACLE_SPEED for placement in dynamic_obstacles
    )
    assert all(
        MIN_TEMPORARY_STOP_INTERVAL
        <= placement.pause_interval
        <= MAX_TEMPORARY_STOP_INTERVAL
        for placement in dynamic_obstacles
    )
    assert len(pause_intervals) > 1


def test_motion_passes_parking_obstacle_outside_right_lane():
    parking_obstacle = ParkingObstacle(x=2.0, y=-0.6, width=0.3, depth=0.25)
    road = RoadFixture()
    road.append(StraightRoad(length=10.0, obstacles=[parking_obstacle]))
    dynamic = ObstaclePlacement(
        dynamic=True,
        track_distance=1.0,
        x=1.0,
        y=-0.2,
        z=0.1,
        yaw=0.0,
        length=0.2,
        width=0.2,
        height=0.2,
        right_lane=True,
        speed=MAX_DYNAMIC_OBSTACLE_SPEED,
        pause_interval=25.0,
        pause_duration=4.0,
        pause_phase=0.0,
    )
    controller = DynamicObstacleController(
        road,
        [dynamic],
        ["dynamic_0"],
        authored_obstacle_ids={id(parking_obstacle)},
    )

    controller.advance(0.0)
    point = controller.advance(10.0)["dynamic_0"]

    assert point.track_distance > 2.0
