"""Start handshake: episode env line and experiment_collect argv."""

from __future__ import annotations

from pathlib import Path

import pytest

from experiments.config import ExperimentConfig

START_SIM = Path(__file__).resolve().parents[2] / "sim" / "scripts" / "start_sim.sh"
from experiments.orchestrator import (
    collector_cli_suffix,
    collector_script_flags,
    wait_for_start_env_line,
)


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_handshake_on_writes_env_and_trigger_flag_positive():
    assert wait_for_start_env_line(True) == "EXPLORER_WAIT_FOR_START=true"
    flags = collector_script_flags(
        timeout_s=90,
        output="/data/experiments/run/run_metrics.json",
        progress_file="/data/experiments/run/.episode_progress.json",
        trigger_start=True,
    )
    assert "--trigger-start" in flags
    assert collector_cli_suffix(trigger_start=True) == "--trigger-start"
    assert "--timeout-s 90" in flags
    assert "--success-coverage 0.8" in flags
    assert "--plateau-stop-s 120" in flags
    assert "--plateau-eps 0.002" in flags
    assert "--output '/data/experiments/run/run_metrics.json'" in flags or (
        "--output /data/experiments/run/run_metrics.json" in flags
    )


def test_handshake_off_omits_trigger_flag_negative():
    assert wait_for_start_env_line(False) == "EXPLORER_WAIT_FOR_START=false"
    flags = collector_script_flags(
        timeout_s=90,
        output="/data/out.json",
        trigger_start=False,
    )
    assert "--trigger-start" not in flags
    assert collector_cli_suffix(trigger_start=False) == ""


def test_start_sim_forwards_wait_for_start_env_positive():
    text = START_SIM.read_text(encoding="utf-8")
    assert "EXPLORER_WAIT_FOR_START" in text
    assert 'wait_for_start_signal:="$WAIT_FOR_START"' in text


def test_config_handshake_defaults_on_positive(tmp_path: Path):
    path = tmp_path / "experiment.yaml"
    path.write_text(
        "experiment_id: handshake_default\n"
        "algorithms:\n"
        "  - id: exploration_policy_greedy\n"
        "scenes: [JmbYfDe2QKZ]\n"
        "seeds: {mode: list, list: [0]}\n",
        encoding="utf-8",
    )
    cfg = ExperimentConfig.from_yaml(path)
    assert cfg.start_handshake is True


def test_config_handshake_opt_out_negative(tmp_path: Path):
    path = tmp_path / "experiment.yaml"
    path.write_text(
        "experiment_id: handshake_off\n"
        "start_handshake: false\n"
        "algorithms:\n"
        "  - id: exploration_policy_greedy\n"
        "scenes: [JmbYfDe2QKZ]\n"
        "seeds: {mode: list, list: [0]}\n",
        encoding="utf-8",
    )
    cfg = ExperimentConfig.from_yaml(path)
    assert cfg.start_handshake is False


def test_collector_flags_use_config_coverage_knobs_positive():
    flags = collector_script_flags(
        timeout_s=90,
        output="/data/out.json",
        success_coverage=0.85,
        plateau_stop_s=0,
        plateau_eps=0.01,
    )
    assert "--success-coverage 0.85" in flags
    assert "--plateau-stop-s 0" in flags
    assert "--plateau-eps 0.01" in flags


def test_config_coverage_knobs_default_positive(tmp_path: Path):
    path = tmp_path / "experiment.yaml"
    path.write_text(
        "experiment_id: labels_default\n"
        "algorithms:\n"
        "  - id: exploration_policy_greedy\n"
        "scenes: [JmbYfDe2QKZ]\n"
        "seeds: {mode: list, list: [0]}\n",
        encoding="utf-8",
    )
    cfg = ExperimentConfig.from_yaml(path)
    assert cfg.success_coverage == pytest.approx(0.80)
    assert cfg.plateau_stop_s == pytest.approx(120.0)
    assert cfg.plateau_eps == pytest.approx(0.002)


def test_config_coverage_knobs_override_positive(tmp_path: Path):
    path = tmp_path / "experiment.yaml"
    path.write_text(
        "experiment_id: labels_override\n"
        "success_coverage: 0.85\n"
        "plateau_stop_s: 0\n"
        "plateau_eps: 0.01\n"
        "algorithms:\n"
        "  - id: exploration_policy_greedy\n"
        "scenes: [JmbYfDe2QKZ]\n"
        "seeds: {mode: list, list: [0]}\n",
        encoding="utf-8",
    )
    cfg = ExperimentConfig.from_yaml(path)
    assert cfg.success_coverage == pytest.approx(0.85)
    assert cfg.plateau_stop_s == pytest.approx(0.0)
    assert cfg.plateau_eps == pytest.approx(0.01)
