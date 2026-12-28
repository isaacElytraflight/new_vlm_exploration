#!/usr/bin/env python3
"""Unit tests for ground-floor island selection (no Habitat import).

Positive: pick the large low-floor island when upper floors exist.
Negative: reject tiny low islands / empty input safely.
Harness: intentional AssertionError is detectable.
"""

from __future__ import annotations

import pytest

import math

from floor_constraint import (
    IslandInfo,
    SpawnSample,
    env_flag_enabled,
    select_ground_floor_island,
    select_largest_ground_island,
    select_spawn_for_seed,
    select_spawn_island,
    select_spawn_with_clearance,
    yaw_to_habitat_quat_coeffs,
)


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_select_spawn_picks_first_with_clearance_positive():
    samples = [
        SpawnSample(0.0, 0.0, 0.0, 0.1),
        SpawnSample(1.0, 0.0, 2.0, 0.5),
        SpawnSample(9.0, 0.0, 9.0, 1.0),
    ]
    picked = select_spawn_with_clearance(samples, min_clearance_m=0.4)
    assert picked.x == 1.0
    assert picked.z == 2.0


def test_select_spawn_falls_back_to_best_clearance_negative():
    """When nothing meets the threshold, still return the roomiest sample."""
    samples = [
        SpawnSample(0.0, 0.0, 0.0, 0.05),
        SpawnSample(1.0, 0.0, 1.0, 0.25),
        SpawnSample(2.0, 0.0, 2.0, 0.15),
    ]
    picked = select_spawn_with_clearance(samples, min_clearance_m=0.4)
    assert picked.clearance_m == 0.25
    assert picked.x == 1.0


def test_select_spawn_empty_raises_negative():
    with pytest.raises(ValueError, match="no spawn samples"):
        select_spawn_with_clearance([], min_clearance_m=0.4)


def test_selects_lowest_large_island_positive():
    """JmbYf-like: big ground floor + upstairs + tiny landings → ground."""
    islands = [
        IslandInfo(index=0, mean_y=0.08, area=63.0),
        IslandInfo(index=1, mean_y=2.67, area=25.0),
        IslandInfo(index=2, mean_y=0.08, area=2.0),
        IslandInfo(index=3, mean_y=3.28, area=1.2),
    ]
    assert select_ground_floor_island(islands, min_area=5.0) == 0


def test_prefers_larger_when_same_height_positive():
    islands = [
        IslandInfo(index=4, mean_y=0.1, area=10.0),
        IslandInfo(index=7, mean_y=0.1, area=40.0),
        IslandInfo(index=1, mean_y=2.0, area=50.0),
    ]
    assert select_ground_floor_island(islands, min_area=5.0) == 7


def test_tiny_low_ignored_when_large_upper_exists_negative():
    """Tiny low pads are not eligible; spawn on the only large (upper) island."""
    islands = [
        IslandInfo(index=2, mean_y=0.05, area=1.0),
        IslandInfo(index=1, mean_y=2.5, area=30.0),
    ]
    assert select_ground_floor_island(islands, min_area=5.0) == 1


def test_all_tiny_falls_back_to_lowest_y_positive():
    islands = [
        IslandInfo(index=2, mean_y=0.05, area=1.0),
        IslandInfo(index=1, mean_y=2.5, area=2.0),
    ]
    assert select_ground_floor_island(islands, min_area=5.0) == 2


def test_empty_islands_raises_negative():
    with pytest.raises(ValueError, match="no islands"):
        select_ground_floor_island([], min_area=5.0)


def test_largest_picks_big_island_within_band_positive():
    """Small lower pad vs a larger island still inside the 1 m ground band."""
    islands = [
        IslandInfo(index=0, mean_y=0.00, area=8.0),
        IslandInfo(index=1, mean_y=0.40, area=100.0),
        IslandInfo(index=2, mean_y=2.50, area=80.0),
    ]
    assert select_ground_floor_island(islands, min_area=5.0) == 0
    assert select_largest_ground_island(islands, min_area=5.0, band_m=1.0) == 1


def test_largest_excludes_island_above_band_negative():
    """A huge upper floor above y0+band must not win the ground spawn."""
    islands = [
        IslandInfo(index=0, mean_y=0.00, area=20.0),
        IslandInfo(index=1, mean_y=2.00, area=200.0),
    ]
    assert select_largest_ground_island(islands, min_area=5.0, band_m=1.0) == 0


def test_largest_tie_prefers_lower_mean_y_then_index_positive():
    islands = [
        IslandInfo(index=3, mean_y=0.20, area=50.0),
        IslandInfo(index=1, mean_y=0.10, area=50.0),
        IslandInfo(index=0, mean_y=0.10, area=50.0),
        IslandInfo(index=2, mean_y=0.00, area=8.0),
    ]
    assert select_largest_ground_island(islands, min_area=5.0, band_m=1.0) == 0


def test_largest_all_tiny_falls_back_to_lowest_y_positive():
    islands = [
        IslandInfo(index=2, mean_y=0.05, area=1.0),
        IslandInfo(index=1, mean_y=2.50, area=2.0),
    ]
    assert select_largest_ground_island(islands, min_area=5.0, band_m=1.0) == 2


def test_largest_empty_islands_raises_negative():
    with pytest.raises(ValueError, match="no islands"):
        select_largest_ground_island([], min_area=5.0, band_m=1.0)


def test_spawn_toggle_off_keeps_lowest_island_positive():
    islands = [
        IslandInfo(index=0, mean_y=0.00, area=8.0),
        IslandInfo(index=1, mean_y=0.40, area=100.0),
    ]
    assert select_spawn_island(
        islands, min_area=5.0, band_m=1.0, largest_ground=False
    ) == 0
    assert select_spawn_island(
        islands, min_area=5.0, band_m=1.0, largest_ground=True
    ) == 1


def test_env_flag_default_on_when_unset_positive(monkeypatch):
    monkeypatch.delenv("HABITAT_SPAWN_LARGEST_GROUND_ISLAND", raising=False)
    assert env_flag_enabled("HABITAT_SPAWN_LARGEST_GROUND_ISLAND", default=True) is True


def test_env_flag_off_values_negative(monkeypatch):
    for raw in ("0", "false", "no", "off", "FALSE"):
        monkeypatch.setenv("HABITAT_GT_REACHABLE_ONLY", raw)
        assert env_flag_enabled("HABITAT_GT_REACHABLE_ONLY", default=True) is False


def test_default_climb_disconnects_stairs_constant():
    """Document the climb threshold used to split stair-connected islands."""
    from floor_constraint import DEFAULT_AGENT_MAX_CLIMB

    assert DEFAULT_AGENT_MAX_CLIMB <= 0.15
    assert DEFAULT_AGENT_MAX_CLIMB > 0.0


def _spread_spawns() -> list[SpawnSample]:
    """Eight well-separated, high-clearance candidates on one floor."""
    return [SpawnSample(float(i) * 3.0, 0.07, 1.0, 1.0) for i in range(8)]


def test_spawn_seed_is_reproducible_positive():
    samples = _spread_spawns()
    first = select_spawn_for_seed(samples, 3, min_clearance_m=0.4)
    second = select_spawn_for_seed(samples, 3, min_clearance_m=0.4)
    assert first == second
    assert first[0].clearance_m >= 0.4


def test_different_seeds_do_not_share_one_start_positive():
    """Same candidate cloud must not collapse every seed onto the first point."""
    samples = _spread_spawns()
    xs = {
        select_spawn_for_seed(samples, seed, min_clearance_m=0.4)[0].x
        for seed in range(12)
    }
    assert len(xs) >= 2
    yaws = {
        select_spawn_for_seed(samples, seed, min_clearance_m=0.4)[1]
        for seed in range(12)
    }
    assert len(yaws) >= 2


def test_low_clearance_pool_still_varies_by_seed_negative():
    """When nothing is roomy enough, do not pin every seed to the max-clearance point."""
    samples = [
        SpawnSample(0.0, 0.0, 0.0, 0.05),
        SpawnSample(5.0, 0.0, 0.0, 0.25),
        SpawnSample(9.0, 0.0, 1.0, 0.15),
    ]
    xs = {
        select_spawn_for_seed(samples, seed, min_clearance_m=0.4)[0].x
        for seed in range(10)
    }
    assert len(xs) >= 2


def test_spawn_for_seed_empty_raises_negative():
    with pytest.raises(ValueError, match="no spawn samples"):
        select_spawn_for_seed([], 1, min_clearance_m=0.4)


def test_yaw_zero_is_identity_quat_positive():
    """Habitat quat_from_coeffs reads (x, y, z, w); identity must be w=1."""
    x, y, z, w = yaw_to_habitat_quat_coeffs(0.0)
    assert (x, y, z, w) == pytest.approx((0.0, 0.0, 0.0, 1.0))


def test_yaw_pi_rotates_about_y_positive():
    x, y, z, w = yaw_to_habitat_quat_coeffs(math.pi)
    assert x == pytest.approx(0.0)
    assert y == pytest.approx(1.0)
    assert z == pytest.approx(0.0)
    assert w == pytest.approx(0.0, abs=1e-6)


def test_quat_coeffs_are_a_4_vector_negative():
    """set_state indexes coeffs[3]; a non-sequence quaternion cannot be used."""
    coeffs = yaw_to_habitat_quat_coeffs(0.4)
    assert len(coeffs) == 4
    assert coeffs[3] == pytest.approx(math.cos(0.2))
