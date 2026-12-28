#!/usr/bin/env python3
"""Unit tests for spawn-connected reachable coverage (no Habitat import).

Positive: denominator is the 4-connected component of the spawn cell.
Negative: a second disconnected component is excluded; toggle-off keeps the
full navigable slice.
Harness: intentional AssertionError is detectable.
"""

from __future__ import annotations

import numpy as np
import pytest

from reachable_coverage import (
    REACHABLE_CONNECTIVITY,
    coverage_cell_counts,
    dilate_mask_8,
    reachable_navigable_mask,
    snap_navigable_cell,
)


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def _two_component_slice() -> np.ndarray:
    """Left 3x3 room and right 2x2 room, separated by a blocked column."""
    navigable = np.zeros((5, 8), dtype=bool)
    navigable[1:4, 1:4] = True  # 9 cells
    navigable[1:3, 5:7] = True  # 4 cells
    return navigable


def test_reachable_mask_is_spawn_component_positive():
    navigable = _two_component_slice()
    mask = reachable_navigable_mask(navigable, spawn_row=2, spawn_col=2)
    assert REACHABLE_CONNECTIVITY == 4
    assert int(np.count_nonzero(mask)) == 9
    assert bool(mask[2, 2])
    assert not bool(mask[1, 5])


def test_reachable_excludes_other_component_negative():
    navigable = _two_component_slice()
    mask = reachable_navigable_mask(navigable, spawn_row=1, spawn_col=5)
    assert int(np.count_nonzero(mask)) == 4
    assert not bool(mask[2, 2])


def test_snap_to_nearest_navigable_when_spawn_blocked_positive():
    navigable = _two_component_slice()
    snapped = snap_navigable_cell(navigable, row=0, col=2, search=2)
    assert snapped is not None
    assert navigable[snapped]
    mask = reachable_navigable_mask(navigable, spawn_row=0, spawn_col=2, search=2)
    assert int(np.count_nonzero(mask)) == 9


def test_snap_fails_outside_radius_negative():
    navigable = np.zeros((6, 6), dtype=bool)
    navigable[5, 5] = True
    assert snap_navigable_cell(navigable, row=0, col=0, search=2) is None
    mask = reachable_navigable_mask(navigable, spawn_row=0, spawn_col=0, search=2)
    assert int(np.count_nonzero(mask)) == 0


def test_coverage_counts_use_reachable_when_toggle_on_positive():
    navigable = _two_component_slice()
    revealed = navigable.copy()
    revealed[1:3, 5:7] = False  # other component unseen
    revealed[1, 1] = False
    num, den, num_total, den_total = coverage_cell_counts(
        revealed,
        navigable,
        spawn_row=2,
        spawn_col=2,
        reachable_only=True,
    )
    assert den == 9
    assert num == 8
    assert den_total == 13
    assert num_total == 8


def test_coverage_counts_toggle_off_matches_full_slice_positive():
    navigable = _two_component_slice()
    revealed = np.zeros_like(navigable)
    revealed[1:4, 1:4] = True
    num, den, num_total, den_total = coverage_cell_counts(
        revealed,
        navigable,
        spawn_row=2,
        spawn_col=2,
        reachable_only=False,
    )
    assert (num, den) == (9, 13)
    assert (num_total, den_total) == (9, 13)


def test_reachable_numerator_ignores_other_component_reveal_negative():
    """Seeing the disconnected room must not inflate reachable coverage."""
    navigable = _two_component_slice()
    revealed = navigable.copy()
    num, den, _num_total, den_total = coverage_cell_counts(
        revealed,
        navigable,
        spawn_row=2,
        spawn_col=2,
        reachable_only=True,
    )
    assert num == 9
    assert den == 9
    assert den_total == 13
    assert num <= den


def test_dilated_reachable_area_excludes_other_room_positive():
    navigable = _two_component_slice()
    mask = reachable_navigable_mask(navigable, spawn_row=2, spawn_col=2)
    dilated = dilate_mask_8(mask)
    # Other room cells stay out of the spawn-component dilation.
    assert not bool(dilated[1, 6])
    assert int(np.count_nonzero(dilated)) > int(np.count_nonzero(mask))
