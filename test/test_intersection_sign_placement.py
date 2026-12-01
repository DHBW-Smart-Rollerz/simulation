import math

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
