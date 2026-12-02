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


def test_slow_creep_resets_from_window_anchor_positive():
    """+0.001 per sample never clears plateau_eps against the running best.

    From 0.79 to 0.85 the cumulative rise from the window anchor does, so the
    window keeps resetting and the run does not stop.
    """
    eps = 0.002
    step = 0.001
    assert step <= eps
    assert 3 * step > eps
    tracker = PlateauTracker(success_coverage=0.80, plateau_eps=eps, plateau_stop_s=120.0)
    for i in range(0, 61):
        t = i * 10.0
        cov = (790 + i) / 1000.0
        tracker.observe(t, cov)
        assert tracker.should_stop(t) is False
        if i == 22:
            # 120 s after the bar (t=100). A best-relative window would already stop.
            assert t == 220.0
            assert cov == pytest.approx(0.812)
            assert tracker.should_stop(t) is False
    assert tracker.coverage_bar_reached_t_s == pytest.approx(100.0)
    assert tracker.best == pytest.approx(0.85)
    assert tracker.should_stop(600.0 + 119.9) is False
    assert tracker.should_stop(600.0 + 120.0) is True


def test_sub_eps_bar_crossing_after_flat_waits_full_window_positive():
    tracker = PlateauTracker(success_coverage=0.80, plateau_eps=0.002, plateau_stop_s=120.0)
    tracker.observe(0.0, 0.799)
    tracker.observe(400.0, 0.799)
    assert tracker.should_stop(400.0) is False
    tracker.observe(400.0, 0.8005)
    assert 0.8005 - 0.799 <= 0.002
    assert tracker.coverage_bar_reached_t_s == pytest.approx(400.0)
    assert tracker.best == pytest.approx(0.8005)
    assert tracker.should_stop(400.0) is False
    assert tracker.should_stop(519.9) is False
    assert tracker.should_stop(520.0) is True


def test_seed4_ceiling_jump_then_flat_stops_after_window_positive():
    tracker = PlateauTracker(success_coverage=0.80, plateau_eps=0.002, plateau_stop_s=120.0)
    tracker.observe(0.0, 0.40)
    tracker.observe(175.0, 0.9007)
    tracker.observe(590.0, 0.9007)
    assert tracker.coverage_bar_reached_t_s == pytest.approx(175.0)
    assert tracker.coverage_peak_t_s == pytest.approx(175.0)
    assert tracker.best == pytest.approx(0.9007)
    assert tracker.should_stop(294.9) is False
    assert tracker.should_stop(295.0) is True
    assert tracker.should_stop(590.0) is True
