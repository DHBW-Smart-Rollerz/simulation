import pytest
from simulation.groundtruth.road.dynamic_obstacles import (
    MAX_OBSTACLE_HEIGHT,
    MAX_OBSTACLE_WIDTH,
    MIN_OBSTACLE_HEIGHT,
    MIN_OBSTACLE_SPACING,
    MIN_OBSTACLE_WIDTH,
    build_road_route,
    generate_obstacle_placements,
)
from simulation.groundtruth.road.sections import StraightRoad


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


@pytest.mark.parametrize("count", [-1, 1.5, True])
def test_invalid_counts_are_rejected(count):
    with pytest.raises(ValueError, match="non-negative integer"):
        generate_obstacle_placements(make_road(), count, 0)


def test_route_samples_right_lane_and_full_track():
    road = make_road(length=2.0)
    route = build_road_route(road)

    assert route[0].y == pytest.approx(-0.2)
    assert route[-1].track_distance == pytest.approx(road.length)
    assert all(point.yaw == pytest.approx(0.0) for point in route)
