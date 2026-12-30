"""Coverage-based run label. No ROS imports.

Isaac's success rule: distance_m > 0 and final_coverage >= success_coverage.
The node's own reason is not rewritten here; callers store it separately.
"""

from __future__ import annotations

import math


def final_label(
    node_reason: str,
    status: str,
    final_coverage: float,
    distance_m: float,
    success_coverage: float = 0.80,
) -> tuple[str, str]:
    """Return ``(status, termination_reason)`` for run_metrics.json.

    Completed and timeout runs at or above the bar with any travel become
    ``(completed, success)``. A timeout under the bar is stored as
    ``(completed, timeout)`` only when coverage and distance are finite and
    ``distance_m > 0``. A timeout with non-finite metrics or zero travel stays
    ``timeout`` so the collector exits non-zero and the run is retried.
    Any other status (error, interrupted, ...) is returned unchanged.
    """
    reason = "" if node_reason is None else str(node_reason)
    state = "" if status is None else str(status)
    if state not in {"completed", "timeout"}:
        return state, reason
    try:
        cov = float(final_coverage)
        dist = float(distance_m)
        bar = float(success_coverage)
    except (TypeError, ValueError):
        cov = dist = bar = float("nan")
    finite = math.isfinite(cov) and math.isfinite(dist) and math.isfinite(bar)
    if finite and cov >= bar and dist > 0.0:
        return "completed", "success"
    if state == "timeout":
        if math.isfinite(cov) and math.isfinite(dist) and dist > 0.0:
            return "completed", "timeout"
        return "timeout", reason if reason else "timeout"
    if not finite:
        return state, reason
    return state, reason


def label_collected_run(
    node_reason: str,
    status: str,
    final_coverage: float,
    distance_m: float,
    success_coverage: float = 0.80,
    *,
    stop_cause: str | None = None,
) -> tuple[str, str, str, bool]:
    """Return ``(status, termination_reason, node_termination_reason, timed_out)``.

    A coverage-plateau stop is handed to ``final_label`` as the caller's status
    (the collector passes ``completed``) and node reason ``coverage_plateau_stop``.
    The stored status and termination reason are exactly the pair ``final_label``
    returns. A plateau under the bar stays ``coverage_plateau_stop``.
    A collector timeout is stored as completed; ``timed_out`` is true whenever
    the raw collector status was timeout and labeling did not turn it into error.
    """
    reason = "" if node_reason is None else str(node_reason)
    state = "" if status is None else str(status)
    if stop_cause == "coverage_plateau":
        reason = "coverage_plateau_stop"
    elif not reason:
        if state == "timeout":
            reason = "timeout"
        elif state != "completed":
            reason = "unknown"
        else:
            # Older explore builds complete without a reason. That was success.
            reason = "success"
    out_status, out_reason = final_label(
        reason,
        state,
        final_coverage,
        distance_m,
        success_coverage,
    )
    timed_out = state == "timeout" and out_status == "completed"
    return out_status, out_reason, reason, timed_out


def collector_exit_code(status: str) -> int:
    """0 for a legitimately finished labeled episode (completed, including timeout)."""
    return 0 if str(status) == "completed" else 1


def status_after_coverage_ipc(status: str, *, ipc_ok: bool) -> str:
    """Coverage-stats IPC failure is an infrastructure error, including on timeout."""
    state = "" if status is None else str(status)
    if ipc_ok:
        return state
    if state in {"completed", "timeout"}:
        return "error"
    return state


def timeout_is_startup_failure(
    *,
    saw_odom: bool,
    trigger_start: bool,
    start_signal_sent: bool,
) -> bool:
    """True when a collector deadline is a startup/infra failure, not a finished episode."""
    if not saw_odom:
        return True
    if trigger_start and not start_signal_sent:
        return True
    return False
