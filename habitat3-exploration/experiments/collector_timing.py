"""Pure collector timing helpers. No ROS imports."""

from __future__ import annotations

import math
from typing import Any, Optional, Sequence


def collector_lag_s(episode_wall_s: Any, duration_s: Any) -> Optional[float]:
    """How much of the explore episode the collector did not cover.

    ``max(0, episode_wall_s - duration)``. Non-numeric inputs yield None.
    """
    try:
        wall = float(episode_wall_s)
        dur = float(duration_s)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(wall) or not math.isfinite(dur):
        return None
    return max(0.0, wall - dur)


def coverage_samples_distance_m(samples: Optional[Sequence[Any]]) -> Optional[float]:
    """Meters field of the last coverage sample, or None when there is none."""
    if not samples:
        return None
    last = samples[-1]
    if not isinstance(last, (list, tuple)) or len(last) < 2:
        return None
    try:
        value = float(last[1])
    except (TypeError, ValueError):
        return None
    if not math.isfinite(value):
        return None
    return value
