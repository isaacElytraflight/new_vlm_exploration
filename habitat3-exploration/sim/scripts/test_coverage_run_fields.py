#!/usr/bin/env python3
"""Unit tests for run_metrics coverage comparison fields (no ROS)."""

from __future__ import annotations

import pytest

from coverage_run_fields import build_coverage_run_fields


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_metrics_fields_when_reachable_toggle_on_positive():
    fields = build_coverage_run_fields(
        mapped_m2=40.0,
        gt_m2=50.0,
        extras={
            "gt_m2_total": 80.0,
            "gt_reachable_only": True,
            "spawn_island": 2,
            "spawn_island_area_m2": 100.5,
            "spawn_island_mean_y": -0.54,
            "spawn_largest_ground_island": True,
        },
        spawn_record=None,
    )
    assert fields["gt_m2"] == pytest.approx(50.0)
    assert fields["gt_m2_total"] == pytest.approx(80.0)
    assert fields["final_coverage"] == pytest.approx(0.8)
    assert fields["final_coverage_total"] == pytest.approx(0.5)
    assert fields["gt_reachable_only"] is True
    assert fields["spawn_island"] == 2
    assert fields["spawn_island_area_m2"] == pytest.approx(100.5)
    assert fields["spawn_island_mean_y"] == pytest.approx(-0.54)
    assert fields["spawn_largest_ground_island"] is True


def test_metrics_fields_toggle_off_uses_total_as_gt_positive():
    fields = build_coverage_run_fields(
        mapped_m2=40.0,
        gt_m2=80.0,
        extras={
            "gt_m2_total": 80.0,
            "gt_reachable_only": False,
            "spawn_island": 0,
            "spawn_island_area_m2": 8.0,
            "spawn_island_mean_y": 0.0,
            "spawn_largest_ground_island": False,
        },
        spawn_record=None,
    )
    assert fields["gt_m2"] == pytest.approx(80.0)
    assert fields["final_coverage"] == pytest.approx(0.5)
    assert fields["final_coverage_total"] == pytest.approx(0.5)
    assert fields["gt_reachable_only"] is False
    assert fields["spawn_largest_ground_island"] is False


def test_metrics_fields_missing_extras_falls_back_to_spawn_record_negative():
    fields = build_coverage_run_fields(
        mapped_m2=10.0,
        gt_m2=20.0,
        extras={},
        spawn_record={
            "island": 1,
            "island_area_m2": 12.0,
            "island_mean_y": 0.2,
            "spawn_largest_ground_island": True,
            "gt_reachable_only": True,
        },
    )
    assert fields["gt_m2_total"] == pytest.approx(20.0)
    assert fields["final_coverage_total"] == pytest.approx(0.5)
    assert fields["spawn_island"] == 1
    assert fields["gt_reachable_only"] is True


def test_metrics_fields_zero_gt_clamps_negative():
    fields = build_coverage_run_fields(
        mapped_m2=5.0,
        gt_m2=0.0,
        extras={"gt_m2_total": 0.0},
        spawn_record=None,
    )
    assert fields["final_coverage"] == pytest.approx(0.0)
    assert fields["final_coverage_total"] == pytest.approx(0.0)
