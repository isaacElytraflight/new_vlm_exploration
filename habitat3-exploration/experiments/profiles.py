"""Named algorithm profiles for experiment matrix cells (Goal C brains)."""

from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from typing import Any, Dict, Mapping


# Canonical brain plugin ids accepted by explore_node / createExplorationBrain.
CANONICAL_BRAINS = frozenset(
    {
        "vlm_tree_dfs",
        "greedy_nearest",
        "vlm_frontier_graph",
        "vlm_choice_dijkstra",
        "vlm_frontier_choice",
        "vlm_frontier_choice_global",
        "vlm_frontier_choice_norad",
        "random_frontier",
    }
)

# Aliases → canonical (matches C++ factory).
BRAIN_ALIASES: Dict[str, str] = {
    "vlm_dfs": "vlm_tree_dfs",
    "vlm_tree_dfs": "vlm_tree_dfs",
    "greedy_nearest": "greedy_nearest",
    "vlm_frontier_graph": "vlm_frontier_graph",
    "vlm_choice_dijkstra": "vlm_choice_dijkstra",
    "vlm_frontier_choice": "vlm_frontier_choice",
    "aitha_vlm": "vlm_frontier_choice",
    "vlm_frontier_choice_global": "vlm_frontier_choice_global",
    "vlm_frontier_choice_norad": "vlm_frontier_choice_norad",
    "random_frontier": "random_frontier",
}


@dataclass(frozen=True)
class ExplorationProfile:
    """ROS / launch knobs frozen into each run's config_json."""

    id: str
    brain_id: str
    dfs_prefer_highest_openness: bool = True
    parent_to_nearest_node: bool = True
    description: str = ""
    # Anti-stuck. Defaults reproduce the pre-replacement greedy behavior.
    blacklist_readmit_steps: int = 0
    blacklist_max_retries: int = 3
    optimistic_plan: bool = False
    optimistic_inflation_m: float = 0.10
    goal_relaxation: bool = False
    unknown_step_cost: float = 1.0
    greedy_clearance_weight: float = 0.0
    greedy_min_clearance_m: float = 0.0
    stubborn_recovery: bool = False
    stubborn_max_tries: int = 10
    forward_fail_trigger: int = 10
    step_budget: int = 0
    gt_navmesh_check: bool = False
    discrete_robot_radius_m: float = 0.20
    # Global/local grid-map split (docs/GLOBAL_LOCAL_GRIDMAP_DESIGN.md).
    # Canon since 2026-11-23: split + optimistic global retry is the default
    # nav mode. Set gridmap_split / split_optimistic_global false per cell for
    # the old single map or the plain split.
    gridmap_split: bool = True
    split_global_radius_m: float = -1.0
    split_local_radius_m: float = 0.12
    split_waypoint_spacing_m: float = 1.0
    split_replan_translate_steps: int = 4
    split_recovery_radius_m: float = 0.10
    local_window_m: float = 8.0
    split_optimistic_global: bool = True
    # 0 keeps the node default (15 px). Aitha 2025 uses 20.
    min_contour_pixels: int = 0
    # None = leave the node default (0.15 m / 5). Emitted into params yaml only
    # when an algorithms[] cell sets the key, so existing files stay identical.
    choice_blacklist_radius_m: float | None = None
    choice_max_frontiers: int | None = None

    def to_dict(self) -> Dict[str, Any]:
        payload = asdict(self)
        if payload.get("choice_blacklist_radius_m") is None:
            payload.pop("choice_blacklist_radius_m", None)
        if payload.get("choice_max_frontiers") is None:
            payload.pop("choice_max_frontiers", None)
        return payload


PROFILES: Dict[str, ExplorationProfile] = {
    "exploration_policy_vlm_default": ExplorationProfile(
        id="exploration_policy_vlm_default",
        brain_id="vlm_tree_dfs",
        dfs_prefer_highest_openness=True,
        parent_to_nearest_node=True,
        description="VLM tree DFS, highest openness first (default stack).",
    ),
    "exploration_policy_greedy": ExplorationProfile(
        id="exploration_policy_greedy",
        brain_id="greedy_nearest",
        dfs_prefer_highest_openness=True,
        parent_to_nearest_node=True,
        description="True nearest-frontier greedy (no tree, no VLM).",
    ),
}


def normalize_brain_id(brain_id: str) -> str:
    key = str(brain_id).strip()
    if key not in BRAIN_ALIASES:
        known = ", ".join(sorted(set(BRAIN_ALIASES) | CANONICAL_BRAINS))
        raise KeyError(f"Unknown brain {brain_id!r}; known: {known}")
    return BRAIN_ALIASES[key]


def get_profile(profile_id: str) -> ExplorationProfile:
    if profile_id not in PROFILES:
        known = ", ".join(sorted(PROFILES))
        raise KeyError(f"Unknown profile {profile_id!r}; known: {known}")
    return PROFILES[profile_id]


def default_profile_for_brain(brain_id: str) -> ExplorationProfile:
    """Synthetic profile when YAML specifies brain without a named profile."""
    nid = normalize_brain_id(brain_id)
    descriptions = {
        "vlm_tree_dfs": "VLM tree DFS (brain-only cell).",
        "greedy_nearest": "True nearest-frontier greedy (brain-only cell).",
        "vlm_frontier_graph": "Frontier graph + numeric VLM (Euclidean kNN cost v1).",
        "vlm_choice_dijkstra": "Dijkstra neighborhood + VLM choice log (score-argmax v1).",
        "vlm_frontier_choice": "Aitha 2025: VLM picks 1 of <=5 frontiers within 3 m "
        "from map + views; DP-list backtracking; 0.15 m blacklist.",
        "vlm_frontier_choice_norad": "vlm_frontier_choice without the 3 m radius: the 5 "
        "closest frontiers anywhere; ends when none are left.",
        "random_frontier": "Same live candidate set as vlm_frontier_choice_norad; "
        "uniform random pick among >=2 candidates; no VLM.",
        "vlm_frontier_choice_global": "vlm_frontier_choice + completeness fallback: when the "
        "DP list is empty, the 5 closest frontiers anywhere become VLM candidates.",
    }
    return ExplorationProfile(
        id=f"brain:{nid}",
        brain_id=nid,
        dfs_prefer_highest_openness=True,
        parent_to_nearest_node=True,
        description=descriptions.get(nid, nid),
    )


def resolve_algorithm_profile(algo: Mapping[str, Any]) -> ExplorationProfile:
    """Resolve ExplorationProfile from algorithms[] cell (brain and/or profile)."""
    algorithm_id = str(algo["id"])
    brain_raw = algo.get("brain")
    profile_raw = algo.get("profile")

    if profile_raw:
        base = get_profile(str(profile_raw))
    elif brain_raw:
        base = default_profile_for_brain(str(brain_raw))
    elif algorithm_id in PROFILES:
        base = get_profile(algorithm_id)
    else:
        base = default_profile_for_brain(algorithm_id)

    if brain_raw:
        base = replace(base, brain_id=normalize_brain_id(str(brain_raw)))
    return _overlay_antistuck(base, algo)


def _as_bool(value: Any) -> bool:
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in {"1", "true", "yes", "on"}:
        return True
    if text in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"expected a boolean, got {value!r}")


def _overlay_antistuck(base: ExplorationProfile, algo: Mapping[str, Any]) -> ExplorationProfile:
    """Copy anti-stuck keys present on an algorithms[] cell. Absent keys stay default."""
    updates: Dict[str, Any] = {}
    ints = (
        "blacklist_readmit_steps",
        "blacklist_max_retries",
        "stubborn_max_tries",
        "forward_fail_trigger",
        "step_budget",
        "split_replan_translate_steps",
        "min_contour_pixels",
        "choice_max_frontiers",
    )
    floats = (
        "optimistic_inflation_m",
        "unknown_step_cost",
        "greedy_clearance_weight",
        "greedy_min_clearance_m",
        "discrete_robot_radius_m",
        "split_global_radius_m",
        "split_local_radius_m",
        "split_waypoint_spacing_m",
        "split_recovery_radius_m",
        "local_window_m",
        "choice_blacklist_radius_m",
    )
    bools = (
        "optimistic_plan",
        "goal_relaxation",
        "stubborn_recovery",
        "gt_navmesh_check",
        "gridmap_split",
        "split_optimistic_global",
    )
    for key in ints:
        if key in algo and algo[key] is not None:
            updates[key] = int(algo[key])
    for key in floats:
        if key in algo and algo[key] is not None:
            updates[key] = float(algo[key])
    for key in bools:
        if key in algo and algo[key] is not None:
            updates[key] = _as_bool(algo[key])
    if not updates:
        return base
    return replace(base, **updates)
