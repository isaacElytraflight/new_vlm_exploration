"""Legitimate timeouts are completed unsuccessful runs; infra errors stay errors."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

_ROOT = Path(__file__).resolve().parents[2]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from experiments.config import ExperimentConfig, expand_matrix, run_id_for  # noqa: E402
from experiments.db import ExperimentDB  # noqa: E402
from experiments.final_label import (  # noqa: E402
    collector_exit_code,
    label_collected_run,
    status_after_coverage_ipc,
    timeout_is_startup_failure,
)
from experiments.orchestrator import (  # noqa: E402
    ExperimentOrchestrator,
    merge_attempt_error_metrics,
)


SMOKE_YAML = """
experiment_id: timeout_record_test
n_runs_per_cell: 2
timeout_s: 900
eval:
  fov_deg: 360
  reveal_radius_m: 5.0
algorithms:
  - id: greedy_nearest
    brain: greedy_nearest
scenes:
  - ac26ZMwG7aT
seeds:
  mode: sequential
  start: 0
artifact_root: artifacts
"""


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_sub_bar_timeout_is_completed_unsuccessful_timed_out_positive():
    status, reason, _node, timed_out = label_collected_run(
        "timeout", "timeout", 0.690, 55.0, 0.80
    )
    assert status == "completed"
    assert reason == "timeout"
    assert timed_out is True
    success = 55.0 > 0.0 and 0.690 >= 0.80
    assert success is False


def test_above_bar_timeout_is_completed_success_positive():
    status, reason, _node, timed_out = label_collected_run(
        "timeout", "timeout", 0.81, 20.0, 0.80
    )
    assert status == "completed"
    assert reason == "success"
    assert timed_out is True


def test_infra_error_stays_error_negative():
    status, reason, _node, timed_out = label_collected_run(
        "", "error", 0.69, 10.0, 0.80
    )
    assert status == "error"
    assert timed_out is False
    assert reason != "success"


def test_collector_exits_zero_for_completed_timeout_positive():
    status, _reason, _node, timed_out = label_collected_run(
        "timeout", "timeout", 0.690, 55.0, 0.80
    )
    assert status == "completed"
    assert timed_out is True
    assert collector_exit_code(status) == 0


def test_collector_exits_nonzero_for_error_negative():
    assert collector_exit_code("error") == 1
    assert collector_exit_code("interrupted") == 1
    assert collector_exit_code("timeout") == 1


def test_zero_travel_timeout_collector_exits_nonzero_negative():
    status, reason, _node, timed_out = label_collected_run(
        "timeout", "timeout", 0.69, 0.0, 0.80
    )
    assert (status, reason) == ("timeout", "timeout")
    assert timed_out is False
    assert collector_exit_code(status) == 1


def test_nonfinite_timeout_collector_exits_nonzero_negative():
    status, _reason, _node, _timed_out = label_collected_run(
        "timeout", "timeout", float("nan"), 12.0, 0.80
    )
    assert status == "timeout"
    assert collector_exit_code(status) == 1


def test_coverage_ipc_failure_on_timeout_is_error_negative():
    assert status_after_coverage_ipc("timeout", ipc_ok=False) == "error"
    assert status_after_coverage_ipc("completed", ipc_ok=False) == "error"


def test_coverage_ipc_ok_leaves_timeout_positive():
    assert status_after_coverage_ipc("timeout", ipc_ok=True) == "timeout"


def test_timeout_after_real_episode_is_not_startup_failure_positive():
    assert (
        timeout_is_startup_failure(
            saw_odom=True, trigger_start=True, start_signal_sent=True
        )
        is False
    )


def test_timeout_without_odom_is_startup_failure_negative():
    assert (
        timeout_is_startup_failure(
            saw_odom=False, trigger_start=True, start_signal_sent=False
        )
        is True
    )
    assert collector_exit_code("error") == 1


def test_timeout_without_start_signal_is_startup_failure_negative():
    assert (
        timeout_is_startup_failure(
            saw_odom=True, trigger_start=True, start_signal_sent=False
        )
        is True
    )


def _write_config(tmp_path: Path) -> Path:
    path = tmp_path / "exp.yaml"
    path.write_text(SMOKE_YAML, encoding="utf-8")
    return path


def _project_and_orch(tmp_path: Path, *, resume: bool = False, dry_run: bool = False):
    cfg_path = _write_config(tmp_path)
    config = ExperimentConfig.from_yaml(cfg_path)
    config.artifact_root = Path("artifacts")
    project = tmp_path / "proj"
    project.mkdir()
    (project / "artifacts").mkdir()
    orch = ExperimentOrchestrator(
        config,
        project_root=project,
        dry_run=dry_run,
        resume=resume,
        progress_file=project / "progress.json",
    )
    spec = next(expand_matrix(config))
    return project, orch, spec, config


class _FakeProc:
    def __init__(self, returncode: int, stdout: str = "", stderr: str = "") -> None:
        self.returncode = returncode
        self._stdout = stdout
        self._stderr = stderr

    def poll(self):
        return self.returncode

    def communicate(self, timeout=None):
        return self._stdout, self._stderr

    def kill(self) -> None:
        return None


def _timeout_payload() -> dict:
    return {
        "status": "completed",
        "error_message": None,
        "termination_reason": "timeout",
        "timed_out": True,
        "final_coverage": 0.690,
        "distance_m": 48.2,
        "duration_s": 900.0,
        "trajectory": [[0.0, 0.0, 0.0], [1.0, 0.0, 10.0]],
        "coverage_samples": [[0.0, 0.0, 0.0], [900.0, 48.2, 0.690]],
        "explore_summary": {"termination_reason": "timeout"},
    }


def _error_payload() -> dict:
    return {
        "status": "error",
        "error_message": "get_coverage_stats failed: ipc down",
        "termination_reason": "unknown",
        "timed_out": False,
        "final_coverage": 0.41,
        "distance_m": 12.0,
        "duration_s": 30.0,
        "trajectory": [[0.0, 0.0, 0.0]],
        "coverage_samples": [[0.0, 0.0, 0.41]],
        "explore_summary": {},
    }


def test_collect_metrics_completed_timeout_keeps_payload_positive(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    _project, orch, spec, _config = _project_and_orch(tmp_path)
    payload = _timeout_payload()
    host_output = tmp_path / "run_metrics.json"

    monkeypatch.setattr(
        subprocess,
        "Popen",
        lambda *a, **k: _FakeProc(0, stdout='{"status": "completed"}'),
    )

    def fake_docker(script: str, *, check: bool = True):
        if script.startswith("cat "):
            return SimpleNamespace(returncode=0, stdout=json.dumps(payload), stderr="")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    orch._docker = fake_docker  # type: ignore[method-assign]
    orch._chown_run_dir = lambda _spec: None  # type: ignore[method-assign]

    got = orch._collect_metrics(spec, host_output, progress_file=None)
    assert got["status"] == "completed"
    assert got["termination_reason"] == "timeout"
    assert got["timed_out"] is True
    assert got["final_coverage"] == pytest.approx(0.690)
    written = json.loads(host_output.read_text(encoding="utf-8"))
    assert written["final_coverage"] == pytest.approx(0.690)
    assert written["trajectory"]


def test_collect_metrics_nonzero_exit_preserves_payload_negative(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    _project, orch, spec, _config = _project_and_orch(tmp_path)
    payload = _error_payload()
    host_output = tmp_path / "run_metrics.json"
    collector_stdout = json.dumps(
        {"status": "error", "output": "/data/experiments/run_metrics.json"}
    )

    monkeypatch.setattr(
        subprocess,
        "Popen",
        lambda *a, **k: _FakeProc(1, stdout=collector_stdout, stderr=""),
    )

    def fake_docker(script: str, *, check: bool = True):
        if script.startswith("cat "):
            return SimpleNamespace(returncode=0, stdout=json.dumps(payload), stderr="")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    orch._docker = fake_docker  # type: ignore[method-assign]
    orch._chown_run_dir = lambda _spec: None  # type: ignore[method-assign]

    got = orch._collect_metrics(spec, host_output, progress_file=None)
    assert got["status"] == "error"
    assert got["error_message"]
    assert "experiment_collect failed" in str(got["error_message"]) or got[
        "error_message"
    ] == payload["error_message"]
    assert got["final_coverage"] == pytest.approx(0.41)
    assert got["distance_m"] == pytest.approx(12.0)
    assert got["trajectory"] == payload["trajectory"]
    assert got["coverage_samples"] == payload["coverage_samples"]
    written = json.loads(host_output.read_text(encoding="utf-8"))
    assert written["status"] == "error"
    assert written["final_coverage"] == pytest.approx(0.41)
    assert written["trajectory"] == payload["trajectory"]


def test_collect_metrics_nonzero_missing_file_still_raises_negative(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    _project, orch, spec, _config = _project_and_orch(tmp_path)
    host_output = tmp_path / "run_metrics.json"

    monkeypatch.setattr(
        subprocess,
        "Popen",
        lambda *a, **k: _FakeProc(1, stdout="", stderr="collector crashed"),
    )

    def fake_docker(script: str, *, check: bool = True):
        if script.startswith("cat "):
            return SimpleNamespace(returncode=1, stdout="", stderr="No such file")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    orch._docker = fake_docker  # type: ignore[method-assign]
    orch._chown_run_dir = lambda _spec: None  # type: ignore[method-assign]

    with pytest.raises(RuntimeError, match="experiment_collect failed"):
        orch._collect_metrics(spec, host_output, progress_file=None)


def _finalize(db: ExperimentDB, spec, run_id: str, status: str) -> None:
    db.insert_run_start(
        run_id=run_id,
        experiment_id=spec.experiment_id,
        algorithm_id=spec.algorithm_id,
        scene_id=spec.scene_id,
        seed=spec.seed,
        config_json="{}",
        artifact_dir="x",
    )
    db.finalize_run(run_id, status=status)


def test_resume_skips_completed_timeout_run_positive(tmp_path: Path):
    cfg_path = _write_config(tmp_path)
    config = ExperimentConfig.from_yaml(cfg_path)
    config.artifact_root = Path("artifacts")
    project = tmp_path / "proj"
    project.mkdir()
    (project / "artifacts").mkdir()

    db = ExperimentDB(project / "artifacts" / "results.sqlite")
    db.initialize()
    specs = list(expand_matrix(config))
    timeout_id = run_id_for(specs[0])
    _finalize(db, specs[0], timeout_id, "completed")

    orch = ExperimentOrchestrator(
        config,
        project_root=project,
        dry_run=True,
        resume=True,
        progress_file=project / "progress.json",
    )
    results = orch.run_all()
    assert any(r.run_id == timeout_id and r.status == "completed" for r in results)
    dry = [r for r in results if r.status == "dry_run"]
    assert timeout_id not in {r.run_id for r in dry}
    assert len(dry) == len(specs) - 1


def test_merge_error_metrics_keeps_this_attempt_payload_positive(tmp_path: Path):
    metrics_path = tmp_path / "run_metrics.json"
    attempt_started_at = 1_000.0
    payload = {
        "status": "timeout",
        "final_coverage": 0.69,
        "distance_m": 0.0,
        "trajectory": [[0.0, 0.0, 0.0]],
    }
    metrics_path.write_text(json.dumps(payload), encoding="utf-8")
    os.utime(metrics_path, (attempt_started_at + 5.0, attempt_started_at + 5.0))

    merged = merge_attempt_error_metrics(
        metrics_path,
        status="error",
        error_message="experiment_collect failed: timeout",
        attempt_started_at=attempt_started_at,
    )
    assert merged["status"] == "error"
    assert merged["error_message"] == "experiment_collect failed: timeout"
    assert merged["final_coverage"] == pytest.approx(0.69)
    assert merged["trajectory"] == payload["trajectory"]
    written = json.loads(metrics_path.read_text(encoding="utf-8"))
    assert written["final_coverage"] == pytest.approx(0.69)


def test_merge_error_metrics_ignores_stale_previous_attempt_negative(tmp_path: Path):
    metrics_path = tmp_path / "run_metrics.json"
    attempt_started_at = 2_000.0
    stale = {
        "status": "completed",
        "final_coverage": 0.91,
        "distance_m": 40.0,
        "trajectory": [[1.0, 2.0, 3.0]],
        "termination_reason": "success",
    }
    metrics_path.write_text(json.dumps(stale), encoding="utf-8")
    os.utime(metrics_path, (attempt_started_at - 30.0, attempt_started_at - 30.0))

    merged = merge_attempt_error_metrics(
        metrics_path,
        status="error",
        error_message="startup failed",
        attempt_started_at=attempt_started_at,
    )
    assert merged["status"] == "error"
    assert merged["error_message"] == "startup failed"
    assert "final_coverage" not in merged
    assert "trajectory" not in merged
    written = json.loads(metrics_path.read_text(encoding="utf-8"))
    assert written == {"status": "error", "error_message": "startup failed"}


def test_resume_retries_error_run_negative(tmp_path: Path):
    cfg_path = _write_config(tmp_path)
    config = ExperimentConfig.from_yaml(cfg_path)
    config.artifact_root = Path("artifacts")
    project = tmp_path / "proj"
    project.mkdir()
    (project / "artifacts").mkdir()

    db = ExperimentDB(project / "artifacts" / "results.sqlite")
    db.initialize()
    specs = list(expand_matrix(config))
    error_id = run_id_for(specs[0])
    _finalize(db, specs[0], error_id, "error")

    orch = ExperimentOrchestrator(
        config,
        project_root=project,
        dry_run=True,
        resume=True,
        progress_file=project / "progress.json",
    )
    results = orch.run_all()
    dry = [r for r in results if r.status == "dry_run"]
    assert error_id in {r.run_id for r in dry}
    assert len(dry) == len(specs)
