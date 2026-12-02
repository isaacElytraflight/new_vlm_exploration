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
    ``(completed, success)``. A timeout under the bar stays a timeout.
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
        return state, reason
    if not (math.isfinite(cov) and math.isfinite(dist) and math.isfinite(bar)):
        return state, reason
    if cov >= bar and dist > 0.0:
        return "completed", "success"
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
