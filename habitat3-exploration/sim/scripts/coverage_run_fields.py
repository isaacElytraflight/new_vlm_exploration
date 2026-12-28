#!/usr/bin/env python3
"""Build run_metrics coverage comparison fields from IPC + spawn record."""

from __future__ import annotations

from typing import Any, Dict, Mapping, Optional


def _as_float(value: Any, default: float = 0.0) -> float:
    try:
        if value is None:
            return float(default)
        return float(value)
    except (TypeError, ValueError):
        return float(default)


def _as_bool(value: Any, default: bool = False) -> bool:
    if value is None:
        return bool(default)
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in {"1", "true", "yes", "on"}:
        return True
    if text in {"0", "false", "no", "off"}:
        return False
    return bool(default)


def _clamp_ratio(mapped_m2: float, gt_m2: float) -> float:
    if float(gt_m2) <= 0.0:
        return 0.0
    return max(0.0, min(1.0, float(mapped_m2) / float(gt_m2)))


def build_coverage_run_fields(
    *,
    mapped_m2: float,
    gt_m2: float,
    extras: Optional[Mapping[str, Any]] = None,
    spawn_record: Optional[Mapping[str, Any]] = None,
) -> Dict[str, Any]:
    """Existing coverage fields plus JR-11 comparison keys.

    ``gt_m2`` is the scoring denominator (reachable when the toggle is on).
    ``gt_m2_total`` is the old full-slice denominator.
    """
    extra = dict(extras or {})
    spawn = dict(spawn_record or {})
    gt = _as_float(gt_m2)
    mapped = _as_float(mapped_m2)
    gt_total = extra.get("gt_m2_total", spawn.get("gt_m2_total", gt))
    gt_total_f = _as_float(gt_total, gt)
    reachable = extra.get("gt_reachable_only", spawn.get("gt_reachable_only"))
    largest = extra.get(
        "spawn_largest_ground_island", spawn.get("spawn_largest_ground_island")
    )
    island = extra.get("spawn_island", spawn.get("spawn_island", spawn.get("island")))
    area = extra.get(
        "spawn_island_area_m2",
        spawn.get("spawn_island_area_m2", spawn.get("island_area_m2")),
    )
    mean_y = extra.get(
        "spawn_island_mean_y",
        spawn.get("spawn_island_mean_y", spawn.get("island_mean_y")),
    )
    island_i: Optional[int]
    try:
        island_i = None if island is None else int(island)
    except (TypeError, ValueError):
        island_i = None
    return {
        "mapped_m2": mapped,
        "gt_m2": gt,
        "final_coverage": _clamp_ratio(mapped, gt),
        "gt_m2_total": gt_total_f,
        "final_coverage_total": _clamp_ratio(mapped, gt_total_f),
        "gt_reachable_only": _as_bool(reachable, default=False),
        "spawn_island": island_i,
        "spawn_island_area_m2": None if area is None else _as_float(area),
        "spawn_island_mean_y": None if mean_y is None else _as_float(mean_y),
        "spawn_largest_ground_island": _as_bool(largest, default=False),
    }
