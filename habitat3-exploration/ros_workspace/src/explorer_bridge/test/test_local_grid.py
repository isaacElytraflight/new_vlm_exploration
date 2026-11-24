"""Local (overwriting) grid for the global/local grid-map split."""

from __future__ import annotations

import math

from explorer_bridge.pc_to_occupancy import integrate_depth_frame, local_window
from explorer_bridge.scan_to_occupancy import FREE, OCCUPIED, OccupancyMap, UNKNOWN

from long_range_scenes import (
    DEFAULT_RANGE_MAX,
    DEFAULT_RANGE_MIN,
    DEFAULT_SAT_EPS,
    DEFAULT_SENSOR_FAR,
    Intrinsics,
    cell_at,
    scene_planar_wall,
)


def _frame(grid, depth, *, overwrite):
    K = Intrinsics()
    integrate_depth_frame(
        grid,
        depth,
        robot_x=0.0,
        robot_y=0.0,
        yaw=0.0,
        fx=K.fx,
        fy=K.fy,
        cx=K.cx,
        cy=K.cy,
        range_min=DEFAULT_RANGE_MIN,
        range_max=DEFAULT_RANGE_MAX,
        sensor_far=DEFAULT_SENSOR_FAR,
        sat_eps=DEFAULT_SAT_EPS,
        subsample=2,
        overwrite=overwrite,
    )


def test_global_add_only_keeps_stale_blockage():
    grid = OccupancyMap(resolution=0.05, initial_size_m=24.0)
    _frame(grid, scene_planar_wall(2.0), overwrite=False)
    assert cell_at(grid, 2.0, 0.0) == OCCUPIED
    _frame(grid, scene_planar_wall(3.0), overwrite=False)
    assert cell_at(grid, 2.0, 0.0) == OCCUPIED  # add-only: never cleared
    assert cell_at(grid, 3.0, 0.0) == OCCUPIED


def test_local_overwrite_clears_false_blockage():
    grid = OccupancyMap(resolution=0.05, initial_size_m=24.0)
    _frame(grid, scene_planar_wall(2.0), overwrite=True)
    assert cell_at(grid, 2.0, 0.0) == OCCUPIED
    _frame(grid, scene_planar_wall(3.0), overwrite=True)
    assert cell_at(grid, 2.0, 0.0) == FREE  # newer view sees through it
    assert cell_at(grid, 3.0, 0.0) == OCCUPIED


def test_local_overwrite_same_frame_hits_survive():
    grid = OccupancyMap(resolution=0.05, initial_size_m=24.0)
    _frame(grid, scene_planar_wall(3.0), overwrite=True)
    assert cell_at(grid, 3.0, 0.0) == OCCUPIED
    assert cell_at(grid, 1.5, 0.0) == FREE


def test_local_window_crop_is_centred_and_aligned():
    grid = OccupancyMap(resolution=0.05, initial_size_m=10.0)
    r, c = grid.world_to_cell(1.0, 1.0)
    grid.data[r, c] = OCCUPIED
    data, ox, oy = local_window(grid, 0.0, 0.0, 4.0)
    assert data.shape == (80, 80)
    # Same cell convention as OccupancyMap.world_to_cell (floor of x / res).
    lc = math.floor((1.0 - ox) / 0.05)
    lr = math.floor((1.0 - oy) / 0.05)
    assert data[lr, lc] == OCCUPIED
    # Window hanging off the grid edge is UNKNOWN there.
    data2, _, _ = local_window(grid, 4.9, 4.9, 4.0)
    assert data2[-1, -1] == UNKNOWN
    assert local_window(grid, 0.0, 0.0, 0.0) is None
