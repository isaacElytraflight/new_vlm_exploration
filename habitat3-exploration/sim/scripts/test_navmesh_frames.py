"""Coordinate round-trip between episode odom and Habitat XZ."""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from navmesh_frames import odom_delta_to_habitat_dxz, privileged_delta_to_odom


def test_harness_positive():
    assert 1 + 1 == 2


def test_harness_negative():
    try:
        assert 1 == 2
    except AssertionError:
        return
    raise AssertionError("negative control did not fail")


def test_odom_delta_roundtrip_positive():
    oyaw = 0.4
    dx_o, dy_o = 1.25, -0.5
    # Inverse of the bridge: privileged dx, dy from an odom delta.
    dx = math.cos(oyaw) * dx_o + math.sin(oyaw) * dy_o
    dy = -math.sin(oyaw) * dx_o + math.cos(oyaw) * dy_o
    back_x, back_y = privileged_delta_to_odom(dx, dy, oyaw)
    assert abs(back_x - dx_o) < 1e-9
    assert abs(back_y - dy_o) < 1e-9
    dhx, dhz = odom_delta_to_habitat_dxz(dx_o, dy_o, oyaw)
    # ros_x = -z, ros_y = -x, so habitat deltas are the negation of the privileged delta.
    assert abs(dhx - (-dy)) < 1e-9
    assert abs(dhz - (-dx)) < 1e-9


def test_zero_delta_stays_put_negative():
    dhx, dhz = odom_delta_to_habitat_dxz(0.0, 0.0, 1.2)
    assert dhx == 0.0
    assert dhz == 0.0
