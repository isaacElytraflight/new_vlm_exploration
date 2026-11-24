"""Odom-frame deltas to Habitat world XZ, matching explorer_bridge and get_pose."""

from __future__ import annotations

import math


def odom_delta_to_habitat_dxz(dx_o: float, dy_o: float, oyaw: float) -> tuple[float, float]:
    """Return ``(d_habitat_x, d_habitat_z)`` for an episode-odom displacement.

    The bridge publishes odom relative to the first privileged pose:

        odom_x = cos(oyaw) * dx - sin(oyaw) * dy
        odom_y = sin(oyaw) * dx + cos(oyaw) * dy

    ``get_pose`` maps Habitat ``(x, y, z)`` to that privileged frame with
    ``ros_x = -z`` and ``ros_y = -x``. This is the inverse of both.
    """
    dx = math.cos(oyaw) * dx_o + math.sin(oyaw) * dy_o
    dy = -math.sin(oyaw) * dx_o + math.cos(oyaw) * dy_o
    return -dy, -dx


def privileged_delta_to_odom(dx: float, dy: float, oyaw: float) -> tuple[float, float]:
    """Bridge formula, for round-trip tests."""
    odom_x = math.cos(oyaw) * dx - math.sin(oyaw) * dy
    odom_y = math.sin(oyaw) * dx + math.cos(oyaw) * dy
    return odom_x, odom_y
