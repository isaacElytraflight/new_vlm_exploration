"""Pure helpers for the anti-stuck ablation: ROS params and the per-run CSV."""

from __future__ import annotations

import csv
import io
import json
from typing import Any, Mapping


ANTISTUCK_CSV_COLUMNS = (
    "false_unreachable_count",
    "stuck_events",
    "recovery_success",
    "final_coverage",
    "termination_reason",
    "node_termination_reason",
)


def _yaml_bool(value: bool) -> str:
    return "true" if value else "false"


def antistuck_params_yaml(profile: Any) -> str:
    """ROS 2 parameter file for ``/explore``. Defaults reproduce current behavior."""
    return (
        "explore:\n"
        "  ros__parameters:\n"
        f"    blacklist_readmit_steps: {int(profile.blacklist_readmit_steps)}\n"
        f"    blacklist_max_retries: {int(profile.blacklist_max_retries)}\n"
        f"    optimistic_plan: {_yaml_bool(bool(profile.optimistic_plan))}\n"
        f"    optimistic_inflation_m: {float(profile.optimistic_inflation_m)}\n"
        f"    goal_relaxation: {_yaml_bool(bool(profile.goal_relaxation))}\n"
        f"    unknown_step_cost: {float(profile.unknown_step_cost)}\n"
        f"    greedy_clearance_weight: {float(profile.greedy_clearance_weight)}\n"
        f"    greedy_min_clearance_m: {float(profile.greedy_min_clearance_m)}\n"
        f"    stubborn_recovery: {_yaml_bool(bool(profile.stubborn_recovery))}\n"
        f"    stubborn_max_tries: {int(profile.stubborn_max_tries)}\n"
        f"    forward_fail_trigger: {int(profile.forward_fail_trigger)}\n"
        f"    step_budget: {int(profile.step_budget)}\n"
        f"    gt_navmesh_check: {_yaml_bool(bool(profile.gt_navmesh_check))}\n"
        f"    discrete_robot_radius_m: {float(profile.discrete_robot_radius_m)}\n"
        + (
            f"    min_contour_pixels: {int(profile.min_contour_pixels)}\n"
            if int(getattr(profile, "min_contour_pixels", 0) or 0) > 0
            else ""
        )
        + (
            f"    choice_blacklist_radius_m: {float(profile.choice_blacklist_radius_m)}\n"
            if getattr(profile, "choice_blacklist_radius_m", None) is not None
            else ""
        )
        + (
            f"    choice_max_frontiers: {int(profile.choice_max_frontiers)}\n"
            if getattr(profile, "choice_max_frontiers", None) is not None
            else ""
        )
    ) + _gridmap_split_yaml(profile)


def _gridmap_split_yaml(profile: Any) -> str:
    """Extra explore keys + a mapper section, only when the split is on.

    With the split off nothing is emitted, so baseline params files are
    byte-identical to before.
    """
    if not bool(getattr(profile, "gridmap_split", False)):
        # Split is the node default now, so the legacy single map must be explicit.
        return (
            "    gridmap_split: false\n"
            "known_pose_pc_mapper:\n"
            "  ros__parameters:\n"
            "    publish_local_grid: false\n"
        )
    return (
        "    gridmap_split: true\n"
        f"    split_global_radius_m: {float(profile.split_global_radius_m)}\n"
        f"    split_local_radius_m: {float(profile.split_local_radius_m)}\n"
        f"    split_waypoint_spacing_m: {float(profile.split_waypoint_spacing_m)}\n"
        f"    split_replan_translate_steps: {int(profile.split_replan_translate_steps)}\n"
        f"    split_recovery_radius_m: {float(profile.split_recovery_radius_m)}\n"
        + (
            "    split_optimistic_global: true\n"
            if bool(getattr(profile, "split_optimistic_global", False))
            else "    split_optimistic_global: false\n"
        )
        + "known_pose_pc_mapper:\n"
        "  ros__parameters:\n"
        "    publish_local_grid: true\n"
        f"    local_window_m: {float(profile.local_window_m)}\n"
    )


def empty_antistuck_summary() -> dict[str, Any]:
    return {
        "false_unreachable_count": 0,
        "stuck_events": 0,
        "recovery_success": 0,
        "termination_reason": "",
    }


def load_antistuck_summary(text: str | None) -> dict[str, Any]:
    """Parse the JSON file explore_node writes. Missing or bad text yields zeros."""
    base = empty_antistuck_summary()
    if not text or not str(text).strip():
        return base
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        return base
    if not isinstance(data, dict):
        return base
    base["false_unreachable_count"] = int(data.get("false_unreachable_count") or 0)
    base["stuck_events"] = int(data.get("stuck_events") or 0)
    base["recovery_success"] = int(data.get("recovery_success") or 0)
    base["termination_reason"] = str(data.get("termination_reason") or "")
    return base


def antistuck_csv_row(
    summary: Mapping[str, Any],
    *,
    final_coverage: float,
    termination_reason: str,
    node_termination_reason: str = "",
) -> dict[str, Any]:
    """``termination_reason`` is the coverage label; the node text is appended."""
    reason = str(termination_reason or summary.get("termination_reason") or "")
    node_reason = str(node_termination_reason or "")
    return {
        "false_unreachable_count": int(summary.get("false_unreachable_count") or 0),
        "stuck_events": int(summary.get("stuck_events") or 0),
        "recovery_success": int(summary.get("recovery_success") or 0),
        "final_coverage": float(final_coverage),
        "termination_reason": reason,
        "node_termination_reason": node_reason,
    }


def render_antistuck_csv(row: Mapping[str, Any]) -> str:
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=list(ANTISTUCK_CSV_COLUMNS), lineterminator="\n")
    writer.writeheader()
    writer.writerow({key: row.get(key, "") for key in ANTISTUCK_CSV_COLUMNS})
    return buf.getvalue()
