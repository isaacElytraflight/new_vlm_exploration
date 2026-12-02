"""Anti-stuck config overlay and per-run CSV."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from experiments.antistuck import (  # noqa: E402
    antistuck_csv_row,
    antistuck_params_yaml,
    load_antistuck_summary,
    render_antistuck_csv,
)
from experiments.config import ExperimentConfig, expand_matrix  # noqa: E402
from experiments.profiles import resolve_algorithm_profile  # noqa: E402


def test_harness_positive():
    assert 1 + 1 == 2


def test_harness_negative():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_disabled_profile_matches_current_behavior_positive():
    profile = resolve_algorithm_profile({"id": "greedy_nearest", "brain": "greedy_nearest"})
    assert profile.blacklist_readmit_steps == 0
    assert profile.optimistic_plan is False
    assert profile.goal_relaxation is False
    assert profile.greedy_clearance_weight == 0.0
    assert profile.stubborn_recovery is False
    assert profile.step_budget == 0
    text = antistuck_params_yaml(profile)
    assert "blacklist_readmit_steps: 0" in text
    assert "optimistic_plan: false" in text
    assert "greedy_clearance_weight: 0.0" in text


def test_cell_overlay_enables_one_feature_positive():
    profile = resolve_algorithm_profile(
        {
            "id": "greedy_blacklist",
            "brain": "greedy_nearest",
            "blacklist_readmit_steps": 150,
            "blacklist_max_retries": 3,
        }
    )
    assert profile.blacklist_readmit_steps == 150
    assert profile.optimistic_plan is False
    assert profile.brain_id == "greedy_nearest"


def test_bad_summary_json_is_empty_negative():
    summary = load_antistuck_summary("not-json")
    assert summary["false_unreachable_count"] == 0
    assert summary["stuck_events"] == 0


def test_csv_row_uses_collector_coverage_positive():
    summary = load_antistuck_summary(
        '{"false_unreachable_count": 4, "stuck_events": 2, '
        '"recovery_success": 1, "termination_reason": "step_budget"}'
    )
    row = antistuck_csv_row(summary, final_coverage=0.81, termination_reason="step_budget")
    text = render_antistuck_csv(row)
    assert text.splitlines()[0] == (
        "false_unreachable_count,stuck_events,recovery_success,"
        "final_coverage,termination_reason,node_termination_reason"
    )
    assert "4,2,1,0.81,step_budget" in text


def test_new_termination_reasons_pass_through_positive():
    for reason in ("degenerate_start", "exhausted_after_failures"):
        summary = load_antistuck_summary(
            '{"false_unreachable_count": 0, "stuck_events": 1, '
            '"recovery_success": 0, "termination_reason": "' + reason + '"}'
        )
        row = antistuck_csv_row(summary, final_coverage=0.2, termination_reason=reason)
        assert row["termination_reason"] == reason
        assert reason in render_antistuck_csv(row)


def test_csv_keeps_node_reason_beside_final_label_positive():
    summary = load_antistuck_summary(
        '{"false_unreachable_count": 1, "stuck_events": 2, '
        '"recovery_success": 0, "termination_reason": "stuck"}'
    )
    row = antistuck_csv_row(
        summary,
        final_coverage=0.901,
        termination_reason="success",
        node_termination_reason="stuck",
    )
    assert row["termination_reason"] == "success"
    assert row["node_termination_reason"] == "stuck"
    text = render_antistuck_csv(row)
    assert text.splitlines()[1] == "1,2,0,0.901,success,stuck"


def test_greedy_stress_matrix_covers_ablation_cells_positive():
    cfg = ExperimentConfig.from_yaml(
        Path(__file__).resolve().parents[1] / "configs" / "greedy_stress.yaml"
    )
    specs = list(expand_matrix(cfg))
    ids = {s.algorithm_id for s in specs}
    assert ids == {
        "greedy_baseline",
        "greedy_blacklist",
        "greedy_optimistic",
        "greedy_goal_relax",
        "greedy_clearance",
        "greedy_antistuck_all",
    }
    assert set(cfg.scenes) == {"JmbYfDe2QKZ", "17DRP5sb8fy", "1LXtFkjw3qL"}
    assert cfg.n_runs_per_cell >= 20
    assert len(specs) == len(ids) * len(cfg.scenes) * cfg.n_runs_per_cell
    by_id = {}
    for spec in specs:
        by_id.setdefault(spec.algorithm_id, spec.profile)
    assert by_id["greedy_baseline"].blacklist_readmit_steps == 0
    assert by_id["greedy_blacklist"].blacklist_readmit_steps == 150
    assert by_id["greedy_optimistic"].optimistic_plan is True
    assert by_id["greedy_goal_relax"].goal_relaxation is True
    assert by_id["greedy_clearance"].greedy_clearance_weight > 0
    assert by_id["greedy_antistuck_all"].stubborn_recovery is True
    assert by_id["greedy_antistuck_all"].step_budget == 1000
    assert by_id["greedy_baseline"].gt_navmesh_check is True


def test_elytra_ui_config_is_one_local_scene_positive():
    cfg_path = Path(__file__).resolve().parents[1] / "configs" / "greedy_antistuck_ui.yaml"
    cfg = ExperimentConfig.from_yaml(cfg_path)
    assert list(cfg.scenes) == ["JmbYfDe2QKZ"]
    specs = list(expand_matrix(cfg))
    ids = {s.algorithm_id for s in specs}
    assert "greedy_antistuck_all" in ids
    assert "greedy_blacklist" in ids
    full = next(s.profile for s in specs if s.algorithm_id == "greedy_antistuck_all")
    assert full.optimistic_plan is True
    assert full.goal_relaxation is True
    assert full.stubborn_recovery is True
    project = (_ROOT / "project.yaml").read_text(encoding="utf-8")
    assert "experiments/configs/greedy_antistuck_ui.yaml" in project


def test_split_optimistic_is_default():
    profile = resolve_algorithm_profile({"id": "greedy", "brain": "greedy_nearest"})
    assert profile.gridmap_split is True
    assert profile.split_optimistic_global is True
    assert "    split_optimistic_global: true\n" in antistuck_params_yaml(profile)


def test_gridmap_split_off_is_explicit():
    profile = resolve_algorithm_profile(
        {"id": "greedy_baseline", "brain": "greedy_nearest", "gridmap_split": False})
    text = antistuck_params_yaml(profile)
    assert "    gridmap_split: false\n" in text
    assert "    publish_local_grid: false\n" in text
    assert "split_local_radius_m" not in text


def test_gridmap_split_on_emits_explore_and_mapper_keys():
    profile = resolve_algorithm_profile(
        {
            "id": "greedy_gridmap_split",
            "brain": "greedy_nearest",
            "gridmap_split": True,
            "split_local_radius_m": 0.12,
            "local_window_m": 6.0,
        }
    )
    assert profile.gridmap_split is True
    text = antistuck_params_yaml(profile)
    assert "    gridmap_split: true\n" in text
    assert "    split_local_radius_m: 0.12\n" in text
    assert "known_pose_pc_mapper:\n  ros__parameters:\n    publish_local_grid: true\n" in text
    assert "    local_window_m: 6.0\n" in text
