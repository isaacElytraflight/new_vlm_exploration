"""Stop once coverage has cleared the bar and then stopped climbing."""

from __future__ import annotations

import pytest

from experiments.plateau import PlateauTracker


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_no_stop_below_bar_negative():
    tracker = PlateauTracker(success_coverage=0.80, plateau_eps=0.002, plateau_stop_s=120.0)
    tracker.observe(0.0, 0.50)
    tracker.observe(500.0, 0.51)
    assert tracker.should_stop(1000.0) is False
    assert tracker.coverage_bar_reached_t_s is None


def test_stop_after_window_positive():
    tracker = PlateauTracker(success_coverage=0.80, plateau_eps=0.002, plateau_stop_s=120.0)
    tracker.observe(10.0, 0.901)
    assert tracker.should_stop(129.9) is False
    assert tracker.should_stop(130.0) is True
    assert tracker.coverage_bar_reached_t_s == pytest.approx(10.0)
    assert tracker.coverage_peak_t_s == pytest.approx(10.0)
    assert tracker.detail(130.0) == "coverage plateau: 0.901 for 120 s after reaching the bar"


def test_increase_above_eps_resets_window_positive():
    tracker = PlateauTracker(success_coverage=0.80, plateau_eps=0.002, plateau_stop_s=120.0)
    tracker.observe(0.0, 0.900)
    tracker.observe(100.0, 0.903)
    assert tracker.should_stop(219.9) is False
    assert tracker.should_stop(220.0) is True
    assert tracker.coverage_peak_t_s == pytest.approx(100.0)


def test_increase_at_eps_does_not_reset_window_negative():
    tracker = PlateauTracker(success_coverage=0.80, plateau_eps=0.002, plateau_stop_s=120.0)
    tracker.observe(0.0, 0.900)
    tracker.observe(50.0, 0.902)
    assert tracker.should_stop(120.0) is True
    assert tracker.coverage_peak_t_s == pytest.approx(50.0)


def test_disabled_when_window_is_zero_negative():
    tracker = PlateauTracker(success_coverage=0.80, plateau_eps=0.002, plateau_stop_s=0.0)
    tracker.observe(0.0, 0.95)
    assert tracker.should_stop(10_000.0) is False


def test_reset_clears_peak_and_bar_negative():
    tracker = PlateauTracker()
    tracker.observe(4.0, 0.91)
    tracker.reset()
    assert tracker.best is None
    assert tracker.coverage_peak_t_s is None
    assert tracker.coverage_bar_reached_t_s is None
    assert tracker.should_stop(10_000.0) is False
