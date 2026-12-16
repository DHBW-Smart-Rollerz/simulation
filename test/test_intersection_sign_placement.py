import math
import random

import numpy as np
import pytest

from simulation.groundtruth.road.config import Config

# Import via the package: sections/__init__.py fixes the import order that
# avoids circular imports.
from simulation.groundtruth.road.sections import Intersection

ANGLES = [math.pi / 2, math.radians(70), math.radians(110)]
SIGN_DISTS = [
    Config.PRIORITY_SIGN_DISTANCE_INTERVALL[0],
    Config.PRIORITY_SIGN_DISTANCE_INTERVALL[1],
    Config.TURN_SIGN_DISTANCE_INTERVALL[0],
    Config.TURN_SIGN_DISTANCE_INTERVALL[1],
]


def _placements(ix: Intersection):
    """(cp_sign function, intersection corner, unit axis pointing away from
    the intersection, sign yaw) for each approach, all in the local frame.

    The yaws match the ones used in Intersection._get_intersection_traffic_signs.
    """
    u = np.array(ix.u.xy)
    u_hat = u / np.linalg.norm(u)
    return {
        "south": (ix.cp_sign_south, ix.z - ix.x + ix.u, np.array([-1.0, 0.0]), 0.0),
        "north": (ix.cp_sign_north, ix.z + ix.x - ix.u, np.array([1.0, 0.0]), math.pi),
        "west": (ix.cp_sign_west, ix.z - ix.x - ix.u, -u_hat, ix._alpha - math.pi / 2),
        "east": (ix.cp_sign_east, ix.z + ix.x + ix.u, u_hat, ix._alpha + math.pi / 2),
    }


@pytest.mark.parametrize("angle", ANGLES)
@pytest.mark.parametrize("sign_dist", SIGN_DISTS)
@pytest.mark.parametrize("side", ["south", "north", "west", "east"])
def test_plate_front_face_is_at_sign_dist(angle, sign_dist, side):
    ix = Intersection(angle=angle)
    cp_sign, corner, away, yaw = _placements(ix)[side]

    pole = np.array(cp_sign(sign_dist).xy)
    # The plate front face lies on the model's -x side of the pole.
    facing = np.array([-math.cos(yaw), -math.sin(yaw)])
    plate_front = pole + Config.SIGN_PLATE_FRONT_OFFSET * facing

    # The plate must face the approaching car, i.e. point away from the intersection.
    assert facing @ away == pytest.approx(1.0)
    assert (plate_front - np.array(corner.xy)) @ away == pytest.approx(sign_dist)


RULES = [
    Intersection.EQUAL,
    Intersection.YIELD,
    Intersection.STOP,
    Intersection.PRIORITY_YIELD,
    Intersection.PRIORITY_STOP,
]
TURNS = [Intersection.STRAIGHT, Intersection.LEFT, Intersection.RIGHT]
DRAWN_FIELDS = [
    ("sign_distance", Config.PRIORITY_SIGN_DISTANCE_INTERVALL),
    ("turn_sign_distance", Config.TURN_SIGN_DISTANCE_INTERVALL),
    ("surface_marking_distance", Config.SURFACE_MARKING_DISTANCE_INTERVALL),
    ("sign_road_padding", Config.SIGN_ROAD_PADDING_INTERVALL),
]


@pytest.mark.parametrize("seed", range(20))
@pytest.mark.parametrize("rule", RULES)
@pytest.mark.parametrize("turn", TURNS)
def test_drawn_distances_are_inside_regulation_intervals(seed, rule, turn):
    random.seed(seed)
    ix = Intersection(rule=rule, turn=turn)
    for name, (lower, upper) in DRAWN_FIELDS:
        assert lower <= getattr(ix, name) <= upper, name


def test_drawn_distances_are_reproducible_with_seed():
    def draw():
        random.seed("smartrollerz")
        return [
            tuple(getattr(ix, name) for name, _ in DRAWN_FIELDS)
            for ix in (Intersection(), Intersection())
        ]

    first, second = draw(), draw()
    assert first == second
    # Two intersections on one track get different distances.
    assert first[0] != first[1]


def test_explicit_distances_are_kept_and_consume_the_same_random_numbers():
    random.seed(1)
    ix = Intersection(sign_distance=0.42, turn_sign_distance=0.2)
    after_explicit = random.random()  # noqa: S311
    random.seed(1)
    Intersection()
    after_drawn = random.random()  # noqa: S311

    assert ix.sign_distance == 0.42
    assert ix.turn_sign_distance == 0.2
    assert after_explicit == after_drawn


@pytest.mark.parametrize("rule", RULES)
@pytest.mark.parametrize("turn", TURNS)
def test_signs_are_placed_with_the_drawn_distances(rule, turn):
    random.seed(0)
    ix = Intersection(rule=rule, turn=turn)
    allowed = []
    for cp_sign in (
        ix.cp_sign_south,
        ix.cp_sign_north,
        ix.cp_sign_west,
        ix.cp_sign_east,
    ):
        allowed.append(np.array(cp_sign(ix.sign_distance).xy))
        allowed.append(np.array(cp_sign(ix.turn_sign_distance).xy))

    for sign in ix.traffic_signs:
        center = np.array(sign._center.xy)
        assert min(np.linalg.norm(center - p) for p in allowed) == pytest.approx(0.0)
