"""Map render overlay tests (positive/negative controls)."""

from __future__ import annotations

import os

import numpy as np
import pytest
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header

from explorer_mission.maprender_node import (
    COLOR_CHOICE_PICK,
    COLOR_CURRENT_RING,
    COLOR_UNVISITED_ALIVE,
    COLOR_UNVISITED_DEAD,
    COLOR_VISITED_ALIVE,
    COLOR_VISITED_DEAD,
    NOT_RATED,
    clear_selected_brain_id_cache,
    frontier_dot_bgr,
    is_pending_choice_pick,
    occupancy_to_bgr,
    openness_label_text,
    paint_frontier_openness,
    read_selected_brain_id,
    uses_choice_score_encoding,
)


def _make_grid(width: int = 20, height: int = 20) -> OccupancyGrid:
    msg = OccupancyGrid()
    msg.header = Header(frame_id="map")
    msg.info.resolution = 0.05
    msg.info.width = width
    msg.info.height = height
    msg.info.origin.position.x = 0.0
    msg.info.origin.position.y = 0.0
    msg.info.origin.orientation.w = 1.0
    data = np.zeros((height, width), dtype=np.int8)
    data[0, :] = 100
    msg.data = data.flatten().tolist()
    return msg


def test_harness_positive():
    assert 1 + 1 == 2


def test_harness_negative():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_occupancy_grid_has_obstacle_border_positive():
    grid = _make_grid()
    arr = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)
    assert arr[0, 0] == 100
    assert arr[10, 10] == 0


def test_mismatched_grid_shape_negative():
    grid = OccupancyGrid()
    grid.header = Header(frame_id="map")
    grid.info.width = 2
    grid.info.height = 2
    grid.data = [0, 0, 0]  # wrong length
    with pytest.raises(ValueError):
        np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)


def test_openness_label_0_to_5_positive():
    for score in range(6):
        assert openness_label_text(score) == str(score)


def test_openness_label_not_rated_negative():
    assert openness_label_text(NOT_RATED) is None


def test_frontier_dot_colors_positive():
    assert frontier_dot_bgr(visited=False, dead=False) == COLOR_UNVISITED_ALIVE
    assert frontier_dot_bgr(visited=True, dead=False) == COLOR_VISITED_ALIVE
    assert frontier_dot_bgr(visited=True, dead=True) == COLOR_VISITED_DEAD
    assert frontier_dot_bgr(visited=False, dead=True) == COLOR_UNVISITED_DEAD


def test_frontier_dot_unvisited_alive_not_grey_negative():
    assert frontier_dot_bgr(visited=False, dead=False) != COLOR_UNVISITED_DEAD


def test_occupancy_to_bgr_is_grayscale_positive():
    """Grid-only render uses gray/black/white — no chroma overlays."""
    grid = np.zeros((10, 10), dtype=np.int8)
    grid[0, :] = 100
    grid[5, 5] = -1
    bgr = occupancy_to_bgr(grid)
    # Every pixel channel-equal (true gray).
    assert np.all(bgr[:, :, 0] == bgr[:, :, 1])
    assert np.all(bgr[:, :, 1] == bgr[:, :, 2])


def test_occupancy_to_bgr_empty_negative():
    bgr = occupancy_to_bgr(np.zeros((0, 0), dtype=np.int8))
    assert bgr.size == 0


@pytest.mark.parametrize(
    "brain_id",
    [
        "vlm_frontier_choice",
        "vlm_frontier_choice_norad",
        "vlm_frontier_choice_global",
        "aitha_vlm",
        "  vlm_frontier_choice_norad\n",
    ],
)
def test_uses_choice_score_encoding_positive(brain_id):
    assert uses_choice_score_encoding(brain_id)


@pytest.mark.parametrize(
    "brain_id",
    [
        "",
        "vlm_tree_dfs",
        "greedy_nearest",
        "vlm_frontier_graph",
        "vlm_choice_dijkstra",
        "unknown_brain",
    ],
)
def test_uses_choice_score_encoding_negative(brain_id):
    assert not uses_choice_score_encoding(brain_id)


def test_pending_choice_pick_score5_unvisited_positive():
    assert is_pending_choice_pick(5, visited=False, fully_explored=False)


def test_pending_choice_pick_visited_or_other_score_negative():
    assert not is_pending_choice_pick(5, visited=True, fully_explored=False)
    assert not is_pending_choice_pick(5, visited=False, fully_explored=True)
    assert not is_pending_choice_pick(1, visited=False, fully_explored=False)


def test_read_selected_brain_id_file_positive(tmp_path):
    path = tmp_path / "selected_brain.id"
    path.write_text("vlm_frontier_choice_norad\n", encoding="utf-8")
    clear_selected_brain_id_cache()
    assert read_selected_brain_id(str(path), environ={}) == "vlm_frontier_choice_norad"


def test_read_selected_brain_id_missing_negative(tmp_path):
    clear_selected_brain_id_cache()
    assert read_selected_brain_id(str(tmp_path / "missing.id"), environ={}) == ""


def test_read_selected_brain_id_env_override_positive(tmp_path):
    path = tmp_path / "selected_brain.id"
    path.write_text("vlm_tree_dfs\n", encoding="utf-8")
    clear_selected_brain_id_cache()
    got = read_selected_brain_id(
        str(path), environ={"MAP_OVERLAY_BRAIN_ID": "vlm_frontier_choice"}
    )
    assert got == "vlm_frontier_choice"


def test_read_selected_brain_id_blank_env_uses_file_negative(tmp_path):
    path = tmp_path / "selected_brain.id"
    path.write_text("greedy_nearest\n", encoding="utf-8")
    clear_selected_brain_id_cache()
    got = read_selected_brain_id(str(path), environ={"MAP_OVERLAY_BRAIN_ID": "  "})
    assert got == "greedy_nearest"


def test_read_selected_brain_id_cache_holds_until_mtime_changes_positive(tmp_path):
    path = tmp_path / "selected_brain.id"
    path.write_text("vlm_frontier_choice_global\n", encoding="utf-8")
    clear_selected_brain_id_cache()
    assert read_selected_brain_id(str(path), environ={}) == "vlm_frontier_choice_global"
    mtime_ns = path.stat().st_mtime_ns
    path.write_text("vlm_tree_dfs\n", encoding="utf-8")
    os.utime(path, ns=(mtime_ns, mtime_ns))
    assert read_selected_brain_id(str(path), environ={}) == "vlm_frontier_choice_global"
    path.write_text("vlm_tree_dfs\n", encoding="utf-8")
    assert read_selected_brain_id(str(path), environ={}) == "vlm_tree_dfs"


def _paint(score, *, choice_encoding, visited=False, fully_explored=False, is_current=False):
    image = np.full((80, 80, 3), 127, dtype=np.uint8)
    paint_frontier_openness(
        image,
        (40, 40),
        score=score,
        visited=visited,
        fully_explored=fully_explored,
        is_current=is_current,
        choice_encoding=choice_encoding,
        radius=4,
    )
    return image


def _count_color(image, bgr):
    return int(np.count_nonzero(np.all(image == np.array(bgr, dtype=np.uint8), axis=2)))


def _ink_outside_dot(image, radius):
    yy, xx = np.ogrid[: image.shape[0], : image.shape[1]]
    outside = (xx - 40) ** 2 + (yy - 40) ** 2 > (radius + 0.5) ** 2
    ink = np.any(image != 127, axis=2)
    return bool(np.any(ink & outside))


def test_choice_pick_star_pixels_positive():
    image = _paint(5, choice_encoding=True)
    assert _count_color(image, COLOR_CHOICE_PICK) > 0
    assert _count_color(image, COLOR_CURRENT_RING) == 0


def test_choice_score1_has_no_star_or_label_negative():
    image = _paint(1, choice_encoding=True)
    assert _count_color(image, COLOR_CHOICE_PICK) == 0
    assert not _ink_outside_dot(image, 4)


def test_choice_score5_visited_has_no_star_negative():
    image = _paint(5, choice_encoding=True, visited=True)
    assert _count_color(image, COLOR_CHOICE_PICK) == 0
    assert not _ink_outside_dot(image, 4)


def test_choice_score5_fully_explored_has_no_star_negative():
    image = _paint(5, choice_encoding=True, fully_explored=True)
    assert _count_color(image, COLOR_CHOICE_PICK) == 0


def test_old_brain_still_draws_openness_label_positive():
    image = _paint(3, choice_encoding=False)
    assert _count_color(image, COLOR_CHOICE_PICK) == 0
    assert _ink_outside_dot(image, 4)


def test_old_brain_score5_is_label_not_star_negative():
    image = _paint(5, choice_encoding=False)
    assert _count_color(image, COLOR_CHOICE_PICK) == 0
    assert _ink_outside_dot(image, 4)


def test_old_brain_unrated_has_no_label_negative():
    image = _paint(NOT_RATED, choice_encoding=False)
    assert not _ink_outside_dot(image, 4)


def test_choice_current_goal_keeps_orange_ring_positive():
    image = _paint(5, choice_encoding=True, is_current=True)
    assert _count_color(image, COLOR_CHOICE_PICK) > 0
    assert _count_color(image, COLOR_CURRENT_RING) > 0
    assert image[40, 40].tolist() != list(COLOR_CURRENT_RING)
