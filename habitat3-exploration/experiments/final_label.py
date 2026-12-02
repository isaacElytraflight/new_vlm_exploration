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
