"""Coverage bar decides the stored success label. The node's reason is kept aside."""

from __future__ import annotations

import pytest

from experiments.final_label import final_label, label_collected_run


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


@pytest.mark.parametrize(
    "node_reason",
    ["stuck", "exhausted_after_failures", "degenerate_start", "timeout", "success", "step_budget"],
)
def test_above_bar_with_distance_is_success_positive(node_reason: str):
    status, reason = final_label(node_reason, "completed", 0.9007, 12.5, 0.80)
    assert status == "completed"
    assert reason == "success"


def test_timeout_above_bar_is_completed_success_positive():
    status, reason = final_label("timeout", "timeout", 0.80, 1.0)
    assert (status, reason) == ("completed", "success")


def test_exact_bar_is_success_positive():
    status, reason = final_label("stuck", "completed", 0.80, 0.01)
    assert (status, reason) == ("completed", "success")


def test_below_bar_keeps_node_reason_negative():
    status, reason = final_label("exhausted_after_failures", "completed", 0.799, 40.0)
    assert (status, reason) == ("completed", "exhausted_after_failures")


def test_timeout_below_bar_is_completed_unsuccessful_negative():
    status, reason = final_label("timeout", "timeout", 0.50, 10.0)
    assert (status, reason) == ("completed", "timeout")
    assert reason != "success"
    status, reason = final_label("stuck", "timeout", 0.50, 10.0)
    assert (status, reason) == ("completed", "timeout")


def test_distance_zero_never_success_negative():
    status, reason = final_label("stuck", "completed", 0.95, 0.0)
    assert reason != "success"
    assert (status, reason) == ("completed", "stuck")
    status, reason = final_label("timeout", "timeout", 0.95, 0.0)
    assert reason != "success"
    assert (status, reason) == ("timeout", "timeout")


def test_timeout_zero_travel_stays_timeout_negative():
    status, reason = final_label("timeout", "timeout", 0.50, 0.0)
    assert (status, reason) == ("timeout", "timeout")
    status, reason, _node, timed_out = label_collected_run(
        "timeout", "timeout", 0.69, 0.0, 0.80
    )
    assert status == "timeout"
    assert timed_out is False


def test_timeout_nonfinite_metrics_stay_timeout_negative():
    status, reason = final_label("timeout", "timeout", float("nan"), 10.0)
    assert (status, reason) == ("timeout", "timeout")
    status, reason = final_label("timeout", "timeout", 0.69, float("inf"))
    assert (status, reason) == ("timeout", "timeout")
    status, reason = final_label("timeout", "timeout", float("nan"), float("nan"))
    assert (status, reason) == ("timeout", "timeout")


def test_error_status_untouched_negative():
    status, reason = final_label("stuck", "error", 0.99, 30.0)
    assert (status, reason) == ("error", "stuck")


def test_interrupted_status_untouched_negative():
    status, reason = final_label("success", "interrupted", 0.99, 30.0)
    assert (status, reason) == ("interrupted", "success")


def test_custom_bar_negative():
    status, reason = final_label("stuck", "completed", 0.85, 5.0, success_coverage=0.90)
    assert (status, reason) == ("completed", "stuck")


def test_plateau_stop_above_bar_is_success_positive():
    status, reason, node_reason, timed_out = label_collected_run(
        "stuck",
        "completed",
        0.9007,
        40.0,
        0.80,
        stop_cause="coverage_plateau",
    )
    assert (status, reason) == final_label(
        "coverage_plateau_stop", "completed", 0.9007, 40.0, 0.80
    )
    assert (status, reason, node_reason, timed_out) == (
        "completed",
        "success",
        "coverage_plateau_stop",
        False,
    )


def test_plateau_stop_under_bar_is_not_success_negative():
    status, reason, node_reason, timed_out = label_collected_run(
        "success",
        "completed",
        0.50,
        30.0,
        0.80,
        stop_cause="coverage_plateau",
    )
    assert (status, reason) == final_label(
        "coverage_plateau_stop", "completed", 0.50, 30.0, 0.80
    )
    assert reason != "success"
    assert (status, reason, node_reason, timed_out) == (
        "completed",
        "coverage_plateau_stop",
        "coverage_plateau_stop",
        False,
    )


def test_plateau_stop_distance_zero_is_not_success_negative():
    status, reason, node_reason, _timed_out = label_collected_run(
        "",
        "completed",
        0.95,
        0.0,
        stop_cause="coverage_plateau",
    )
    assert (status, reason) == ("completed", "coverage_plateau_stop")
    assert node_reason == "coverage_plateau_stop"


def test_plateau_stop_error_status_untouched_negative():
    status, reason, node_reason, timed_out = label_collected_run(
        "stuck",
        "error",
        0.99,
        30.0,
        stop_cause="coverage_plateau",
    )
    assert (status, reason, node_reason, timed_out) == (
        "error",
        "coverage_plateau_stop",
        "coverage_plateau_stop",
        False,
    )


def test_empty_completed_reason_is_success_positive():
    status, reason, node_reason, timed_out = label_collected_run("", "completed", 0.50, 1.0)
    assert (status, reason, node_reason, timed_out) == ("completed", "success", "success", False)


def test_empty_timeout_under_bar_is_completed_timed_out_negative():
    status, reason, node_reason, timed_out = label_collected_run("", "timeout", 0.20, 1.0)
    assert (status, reason, node_reason, timed_out) == ("completed", "timeout", "timeout", True)
    assert reason != "success"


def test_sub_bar_timeout_label_collected_run_positive():
    status, reason, node_reason, timed_out = label_collected_run(
        "timeout", "timeout", 0.690, 42.0, 0.80
    )
    assert (status, reason, node_reason, timed_out) == (
        "completed",
        "timeout",
        "timeout",
        True,
    )
    assert reason != "success"


def test_above_bar_timeout_label_collected_run_success_positive():
    status, reason, node_reason, timed_out = label_collected_run(
        "timeout", "timeout", 0.80, 1.0, 0.80
    )
    assert (status, reason, node_reason, timed_out) == (
        "completed",
        "success",
        "timeout",
        True,
    )


def test_infra_error_label_collected_run_untouched_negative():
    status, reason, node_reason, timed_out = label_collected_run(
        "stuck", "error", 0.69, 12.0, 0.80
    )
    assert (status, reason, node_reason, timed_out) == ("error", "stuck", "stuck", False)
