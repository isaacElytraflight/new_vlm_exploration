"""Collector lag and coverage-sample distance (no ROS)."""

from __future__ import annotations

import pytest

from experiments.collector_timing import collector_lag_s, coverage_samples_distance_m


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_collector_lag_is_explore_wall_minus_duration_positive():
    assert collector_lag_s(30.0, 12.5) == pytest.approx(17.5)


def test_collector_lag_does_not_go_negative_when_collector_ran_longer():
    assert collector_lag_s(10.0, 18.0) == pytest.approx(0.0)


def test_collector_lag_missing_wall_negative():
    assert collector_lag_s(None, 4.0) is None
    assert collector_lag_s("nope", 4.0) is None


def test_coverage_samples_distance_uses_last_meters_positive():
    samples = [[0.0, 1.5, 0.1], [2.0, 9.25, 0.4]]
    assert coverage_samples_distance_m(samples) == pytest.approx(9.25)


def test_coverage_samples_distance_empty_negative():
    assert coverage_samples_distance_m([]) is None
    assert coverage_samples_distance_m(None) is None
    assert coverage_samples_distance_m([[1.0]]) is None
