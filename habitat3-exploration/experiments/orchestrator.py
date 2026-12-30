"""Host-side batch orchestrator: matrix expand → docker episode → SQLite."""

from __future__ import annotations

import base64
import json
import os
import shlex
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Set

from experiments.antistuck import antistuck_params_yaml
from experiments.apply_profile_policy import apply_profile_failure_is_fatal
from experiments.config import (
    ExperimentConfig,
    RunSpec,
    expand_matrix,
    frozen_config_json,
    run_id_for,
)
from experiments.db import ExperimentDB, utc_now_iso
from experiments.media_cleanup import cleanup_run_media
from experiments.metrics import compute_revisit_bins, coverage_ratio
from experiments.package import write_run_package, write_run_info
from experiments.progress import ProgressWriter
from experiments.state import ExperimentState, config_fingerprint


# Host env vars forwarded into each episode's .env (container paths), so a
# campaign can send VLM decision logs / prompt dumps to its own files.
# GEMINI_API_KEY is intentionally absent: it is passed on `docker exec -e`
# and must never be written into the per-run .env.
EPISODE_ENV_PASSTHROUGH = (
    "VLM_CHOICE_LOG",
    "VLM_CHOICE_DUMP_DIR",
    "VLM_CHOICE_DUMP_FIRST",
    "VLM_BACKEND",
    "VLM_GEMINI_MODEL",
    "VLM_GEMINI_THINKING_LEVEL",
    "VLM_GEMINI_MAX_OUTPUT_TOKENS",
    "VLM_GEMINI_TIMEOUT_S",
    "VLM_GEMINI_MAX_TRIES",
    "VLM_GEMINI_STRUCTURED",
    "VLM_GEMINI_DECISION_MODEL",
    "VLM_GEMINI_DECISION_TIMEOUT_S",
    "VLM_GEMINI_DECISION_MAX_RETRY_S",
    "VLM_GEMINI_DECISION_BACKOFF_S",
    "VLM_GEMINI_DECISION_MAX_TRIES",
    "VLM_CHOICE_HISTORY_TURNS",
    "VLM_CHOICE_HISTORY_IMAGES",
    "VLM_CHOICE_INCLUDE_MAP",
    "VLM_CHOICE_INCLUDE_VIEWS",
    "VLM_OPENAI_BASE_URL",
    "VLM_OPENAI_MODEL",
    "VLM_OPENAI_API_KEY_ENV",
    "VLM_OPENAI_TIMEOUT_S",
    "VLM_OPENAI_MAX_TRIES",
    "VLM_OPENAI_BACKOFF_S",
    "VLM_OPENAI_MAX_TOKENS",
    "VLM_OPENAI_TEMPERATURE",
    "HABITAT_SPAWN_LARGEST_GROUND_ISLAND",
    "HABITAT_GT_REACHABLE_ONLY",
    "HABITAT_GROUND_ISLAND_BAND_M",
    "HABITAT_GROUND_MIN_ISLAND_AREA",
)


_OPENAI_COMPAT_BACKENDS = frozenset({"openai_compat", "openrouter", "openai"})


def gemini_key_passthrough() -> bool:
    """True when this process should hand GEMINI_API_KEY to the episode.

    The value stays in the environment. Callers put only the variable name
    on the docker command line (`-e GEMINI_API_KEY`).
    """
    backend = os.environ.get("VLM_BACKEND", "").strip().lower()
    return backend in {"gemini", "gemini_decision"} and bool(
        os.environ.get("GEMINI_API_KEY", "").strip()
    )


def openai_compat_key_name() -> str:
    """Env var name that holds the OpenAI-compat key. Never returns the value."""
    return os.environ.get("VLM_OPENAI_API_KEY_ENV", "").strip() or "OPENROUTER_API_KEY"


def openai_compat_key_passthrough() -> bool:
    """True when the named OpenAI-compat key should be forwarded by name only."""
    backend = os.environ.get("VLM_BACKEND", "").strip().lower()
    if backend not in _OPENAI_COMPAT_BACKENDS:
        return False
    name = openai_compat_key_name()
    return bool(os.environ.get(name, "").strip())


def docker_exec_argv(container: str, script: str) -> list[str]:
    """`docker exec` argv. The API key, when forwarded, is a name with no value."""
    cmd = ["docker", "exec"]
    if gemini_key_passthrough():
        cmd.extend(["-e", "GEMINI_API_KEY"])
    if openai_compat_key_passthrough():
        cmd.extend(["-e", openai_compat_key_name()])
    cmd.extend([container, "bash", "-lc", script])
    return cmd


def episode_env_lines() -> list[str]:
    """Non-secret host env lines written into the per-run episode .env."""
    lines: list[str] = []
    for key in EPISODE_ENV_PASSTHROUGH:
        value = os.environ.get(key)
        if value:
            lines.append(f"{key}={value}")
    return lines


def wait_for_start_env_line(enabled: bool) -> str:
    """Episode .env line that holds explore until the collector calls start."""
    return "EXPLORER_WAIT_FOR_START=true" if enabled else "EXPLORER_WAIT_FOR_START=false"


def collector_cli_suffix(*, trigger_start: bool) -> str:
    """Extra experiment_collect flags. Empty when the handshake is off."""
    return "--trigger-start" if trigger_start else ""


def metrics_written_during_attempt(path: Path, attempt_started_at: float) -> bool:
    """True when ``path`` was written at or after this run attempt started."""
    try:
        return path.is_file() and float(path.stat().st_mtime) >= float(attempt_started_at)
    except OSError:
        return False


def merge_attempt_error_metrics(
    metrics_path: Path,
    *,
    status: str,
    error_message: Optional[str],
    attempt_started_at: float,
) -> Dict[str, Any]:
    """Keep this attempt's collector metrics, but never reuse a stale prior file."""
    existing: Dict[str, Any] = {}
    if metrics_written_during_attempt(metrics_path, attempt_started_at):
        try:
            loaded = json.loads(metrics_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            loaded = None
        if isinstance(loaded, dict):
            existing = loaded
    existing["status"] = status
    existing["error_message"] = error_message
    metrics_path.write_text(json.dumps(existing, indent=2), encoding="utf-8")
    return existing


def _fmt_collector_float(value: float) -> str:
    return f"{float(value):.6g}"


def collector_script_flags(
    *,
    timeout_s: int,
    output: str,
    progress_file: str = "",
    trigger_start: bool = False,
    success_coverage: float = 0.80,
    plateau_stop_s: float = 120.0,
    plateau_eps: float = 0.002,
) -> str:
    """Argv tail passed to experiment_collect.py inside the episode container."""
    progress_arg = (
        f"--progress-file {shlex.quote(progress_file)} " if progress_file else ""
    )
    trigger_arg = collector_cli_suffix(trigger_start=trigger_start)
    if trigger_arg:
        trigger_arg += " "
    return (
        f"--timeout-s {int(timeout_s)} "
        f"--success-coverage {_fmt_collector_float(success_coverage)} "
        f"--plateau-stop-s {_fmt_collector_float(plateau_stop_s)} "
        f"--plateau-eps {_fmt_collector_float(plateau_eps)} "
        f"--output {shlex.quote(output)} "
        f"{trigger_arg}"
        f"{progress_arg}"
    )


def build_tmux_episode_start_cmd(env_file: str) -> str:
    """Shell snippet to (re)create the habitat tmux session running start_sim.sh.

    Killing the last tmux session can tear down the server; without start-server
    + a short settle, `new-session` races and fails with
    "server exited unexpectedly".

    When GEMINI_API_KEY is being forwarded, the tmux server itself is recreated
    first. A server left over from an earlier episode does not inherit the
    variable, and new sessions copy the server environment, not the client's.
    """
    reset = ""
    if gemini_key_passthrough() or openai_compat_key_passthrough():
        reset = "tmux kill-server 2>/dev/null || true; sleep 0.5; "
    return (
        reset
        + "tmux kill-session -t habitat 2>/dev/null || true; "
        "sleep 0.5; "
        "tmux start-server; "
        "tmux new-session -d -s habitat "
        f"'set -a && source {shlex.quote(env_file)} && set +a && "
        f"bash /workspace/scripts/start_sim.sh'"
    )


def tmux_start_looks_ok(*, new_session_rc: int, has_session_rc: int) -> bool:
    """True when new-session succeeded and `tmux has-session -t habitat` agrees."""
    return int(new_session_rc) == 0 and int(has_session_rc) == 0


@dataclass
class OrchestratorResult:
    run_id: str
    status: str
    error_message: Optional[str] = None


class ExperimentOrchestrator:
    def __init__(
        self,
        config: ExperimentConfig,
        *,
        project_root: Path,
        dry_run: bool = False,
        progress_file: Path | str | None = None,
        resume: bool = True,
        fresh: bool = False,
    ) -> None:
        self.config = config
        self.project_root = project_root.resolve()
        self.dry_run = dry_run
        self.resume = bool(resume) and not bool(fresh)
        self.fresh = bool(fresh)
        self.progress_file = Path(progress_file) if progress_file else None
        self.progress = ProgressWriter(self.progress_file)
        self.db_path = self.project_root / config.artifact_root / "results.sqlite"
        self.db = ExperimentDB(self.db_path)
        self.db.initialize()
        self._specs = list(expand_matrix(config))
        self._exp_dir = (
            self.project_root / config.artifact_root / config.experiment_id
        )
        self._exp_dir.mkdir(parents=True, exist_ok=True)
        self._state = ExperimentState(self._exp_dir / "experiment_state.json")
        self._fingerprint = config_fingerprint(
            json.dumps(
                {
                    "experiment_id": config.experiment_id,
                    "algorithms": config.algorithms,
                    "scenes": config.scenes,
                    "seeds": config.seeds,
                    "n_runs_per_cell": config.n_runs_per_cell,
                    "timeout_s": config.timeout_s,
                    "eval": {
                        "fov_deg": config.eval.fov_deg,
                        "reveal_radius_m": config.eval.reveal_radius_m,
                    },
                },
                sort_keys=True,
            )
        )

    def _completed_ids(self) -> Set[str]:
        completed: Set[str] = set()
        if not self.resume:
            return completed
        completed.update(self.db.list_completed_run_ids(self.config.experiment_id))
        completed.update(self._state.completed_ids())
        return completed

    def run_all(self) -> List[OrchestratorResult]:
        total = len(self._specs)
        if self.fresh:
            self._state.load_or_create(
                experiment_id=self.config.experiment_id,
                total_runs=total,
                fingerprint=self._fingerprint,
                fresh=True,
            )
        else:
            self._state.load_or_create(
                experiment_id=self.config.experiment_id,
                total_runs=total,
                fingerprint=self._fingerprint,
                fresh=False,
            )

        interrupted = self.db.mark_running_interrupted(self.config.experiment_id)
        for rid in interrupted:
            self._state.set_interrupted(rid)

        completed_ids = self._completed_ids()
        pending = [s for s in self._specs if run_id_for(s) not in completed_ids]
        completed_prior = total - len(pending)
        resumed = self.resume and completed_prior > 0

        self.progress.update(
            experiment_id=self.config.experiment_id,
            count=completed_prior,
            total=total,
            percent=int(round(100.0 * completed_prior / total)) if total else 0,
            step="starting",
            detail=(
                f"Resuming {completed_prior}/{total}."
                if resumed
                else f"Starting ablation ({total} run(s))."
            ),
            complete=False,
            cancel_requested=False,
            completed_prior=completed_prior,
            remaining=len(pending),
            current_index=completed_prior,
            resumed=resumed,
        )

        write_run_info(
            self._exp_dir / "campaign_info.json",
            {
                "schema_version": 1,
                "experiment_id": self.config.experiment_id,
                "algorithms": list(self.config.algorithms),
                "scenes": list(self.config.scenes),
                "seeds": dict(self.config.seeds),
                "n_runs_per_cell": self.config.n_runs_per_cell,
                "timeout_s": self.config.timeout_s,
                "eval": {
                    "fov_deg": self.config.eval.fov_deg,
                    "reveal_radius_m": self.config.eval.reveal_radius_m,
                },
                "container_name": self.config.container_name,
                "total_runs": total,
                "fresh": self.fresh,
                "resume": self.resume,
            },
        )

        results: List[OrchestratorResult] = []
        # Count already-completed cells as successes for the summary.
        for run_id in sorted(completed_ids):
            if any(run_id_for(s) == run_id for s in self._specs):
                results.append(OrchestratorResult(run_id=run_id, status="completed"))

        done_count = completed_prior
        for offset, spec in enumerate(pending):
            if self.progress.cancel_requested():
                self.progress.update(
                    step="cancelled",
                    detail="Ablation cancelled before next run.",
                    complete=True,
                    completed_prior=completed_prior,
                    remaining=len(pending) - offset,
                    current_index=done_count,
                    resumed=resumed,
                )
                break
            index = done_count + 1
            result = self.run_one(spec, index=index, total=total, resumed=resumed)
            results.append(result)
            done_count = index
            remaining = max(0, total - done_count)
            self.progress.update(
                completed_prior=completed_prior,
                remaining=remaining,
                current_index=done_count,
                resumed=resumed,
            )

        failed = [r for r in results if r.status not in {"completed", "dry_run"}]
        self.progress.update(
            count=done_count,
            total=total,
            percent=100 if done_count >= total else int(round(100.0 * done_count / total)),
            step="complete" if not failed else "finished_with_errors",
            detail=(
                f"Finished {done_count}/{total} run(s); failed={len(failed)}."
            ),
            complete=True,
            completed_prior=completed_prior,
            remaining=max(0, total - done_count),
            current_index=done_count,
            resumed=resumed,
        )
        return results

    def _report(
        self,
        *,
        index: int,
        total: int,
        spec: RunSpec,
        step: str,
        detail: str,
        phase: str = "",
        resumed: bool = False,
        completed_prior: int = 0,
    ) -> None:
        run_label = (
            f"Run {index}/{total} — {spec.algorithm_id} @ {spec.scene_id} seed={spec.seed}"
        )
        full_detail = f"{run_label} — {detail}"
        if phase:
            full_detail = f"{run_label} — {phase}: {detail}"
        self.progress.update(
            experiment_id=spec.experiment_id,
            count=max(0, index - 1),
            total=total,
            percent=int(round(100.0 * (index - 1) / total)) if total else 0,
            step=step,
            detail=full_detail,
            run_id=run_id_for(spec),
            algorithm_id=spec.algorithm_id,
            scene_id=spec.scene_id,
            seed=spec.seed,
            phase=phase,
            complete=False,
            completed_prior=completed_prior,
            remaining=max(0, total - (index - 1)),
            current_index=max(0, index - 1),
            resumed=resumed,
        )

    def run_one(
        self,
        spec: RunSpec,
        *,
        index: int = 1,
        total: int = 1,
        resumed: bool = False,
    ) -> OrchestratorResult:
        run_id = run_id_for(spec)
        artifact_dir = self.project_root / spec.artifact_root / spec.experiment_id / run_id
        artifact_dir.mkdir(parents=True, exist_ok=True)
        started_at = utc_now_iso()
        attempt_started_at = time.time()
        completed_prior = max(0, index - 1)

        if self.dry_run:
            print(f"[dry-run] would execute {run_id}")
            return OrchestratorResult(run_id=run_id, status="dry_run")

        self._report(
            index=index,
            total=total,
            spec=spec,
            step="recording_run",
            detail="writing SQLite row",
            resumed=resumed,
            completed_prior=completed_prior,
        )
        self._state.set_interrupted(run_id)

        self.db.insert_run_start(
            run_id=run_id,
            experiment_id=spec.experiment_id,
            algorithm_id=spec.algorithm_id,
            scene_id=spec.scene_id,
            seed=spec.seed,
            config_json=frozen_config_json(spec),
            artifact_dir=str(artifact_dir.relative_to(self.project_root)),
            started_at=started_at,
        )

        metrics_path = artifact_dir / "run_metrics.json"
        status = "error"
        error_message: Optional[str] = None
        payload: Dict[str, Any] = {}
        # Keep episode progress inside the run package (not experiments/ root).
        progress_file = artifact_dir / ".episode_progress.json"
        stop_flag = artifact_dir / ".collectors_stop"

        try:
            if stop_flag.exists():
                stop_flag.unlink()
            self._report(
                index=index,
                total=total,
                spec=spec,
                step="prepare_scene",
                detail="setting scene + spawn seed",
                resumed=resumed,
                completed_prior=completed_prior,
            )
            self._prepare_scene(spec)
            self._report(
                index=index,
                total=total,
                spec=spec,
                step="start_episode",
                detail="launching ROS + Habitat stack",
                resumed=resumed,
                completed_prior=completed_prior,
            )
            self._start_episode(spec)
            self._report(
                index=index,
                total=total,
                spec=spec,
                step="wait_explore_node",
                detail="waiting for /explore",
                resumed=resumed,
                completed_prior=completed_prior,
            )
            self._wait_for_explore_node(
                spec, index=index, total=total, resumed=resumed, completed_prior=completed_prior
            )
            self._report(
                index=index,
                total=total,
                spec=spec,
                step="apply_profile",
                detail=f"{spec.profile.id} brain={spec.profile.brain_id}",
                resumed=resumed,
                completed_prior=completed_prior,
            )
            self._apply_profile(spec)
            self._start_sidecar_collectors(spec, artifact_dir, stop_flag)
            self._report(
                index=index,
                total=total,
                spec=spec,
                step="collect_metrics",
                detail="episode running",
                phase="starting",
                resumed=resumed,
                completed_prior=completed_prior,
            )
            payload = self._collect_metrics(spec, metrics_path, progress_file=progress_file)
            status = str(payload.get("status", "error"))
            error_message = payload.get("error_message")
            if self.progress.cancel_requested() and status == "completed":
                # rare: completed as cancel landed
                pass
        except Exception as exc:  # noqa: BLE001 — record orchestration failures
            msg = str(exc)
            if self.progress.cancel_requested() or "cancel" in msg.lower():
                status = "interrupted"
                error_message = msg or "interrupted by operator"
            else:
                status = "error"
                error_message = msg
            self._chown_run_dir(spec)
            existing = merge_attempt_error_metrics(
                metrics_path,
                status=status,
                error_message=error_message,
                attempt_started_at=attempt_started_at,
            )
            if not payload:
                payload = existing
        finally:
            self._stop_sidecar_collectors(stop_flag)
            self._report(
                index=index,
                total=total,
                spec=spec,
                step="stop_episode",
                detail="cleanup",
                resumed=resumed,
                completed_prior=completed_prior,
            )
            self._stop_episode()
            self._chown_run_dir(spec)
            self._pull_sidecar_artifacts(spec, artifact_dir)
            cleanup_run_media(
                artifact_dir,
                container_name=self.config.container_name,
                container_run_dir=self._container_run_dir(spec),
                try_encode=True,
            )

        finished_at = utc_now_iso()
        duration_s = payload.get("duration_s")
        distance_m = payload.get("distance_m")
        final_coverage = payload.get("final_coverage")
        if final_coverage is None and payload.get("mapped_m2") is not None:
            final_coverage = coverage_ratio(
                float(payload["mapped_m2"]), float(payload.get("gt_m2") or 0.0)
            )

        trajectory = payload.get("trajectory") or []
        revisit = compute_revisit_bins(
            [(float(p[0]), float(p[1])) for p in trajectory if len(p) >= 2]
        )

        summary = {
            "status": status,
            "error_message": error_message,
            "final_coverage": final_coverage,
            "distance_m": distance_m,
            "duration_s": duration_s,
            "algorithm_id": spec.algorithm_id,
            "scene_id": spec.scene_id,
            "seed": spec.seed,
            "eval": {
                "fov_deg": spec.eval_config.fov_deg,
                "reveal_radius_m": spec.eval_config.reveal_radius_m,
            },
            "started_at": started_at,
            "finished_at": finished_at,
        }

        write_run_package(
            artifact_dir,
            run_id=run_id,
            experiment_id=spec.experiment_id,
            algorithm_id=spec.algorithm_id,
            scene_id=spec.scene_id,
            seed=spec.seed,
            status=status,
            eval_fov_deg=spec.eval_config.fov_deg,
            eval_reveal_radius_m=spec.eval_config.reveal_radius_m,
            coverage_samples=payload.get("coverage_samples") or [],
            trajectory=trajectory,
            summary=summary,
            revisit_bins=revisit,
            brain_id=spec.profile.brain_id,
            scene_path=spec.scene_path,
            environment={
                "container_name": self.config.container_name,
                "project_root": str(self.project_root),
                "artifact_root": str(spec.artifact_root),
                "navigation_stack": "nav2",
                "sim": "habitat3",
            },
        )

        self.db.finalize_run(
            run_id,
            status=status,
            finished_at=finished_at,
            error_message=error_message,
            final_coverage=final_coverage,
            distance_m=distance_m,
            duration_s=duration_s,
            coverage_samples=payload.get("coverage_samples"),
            revisit_bins=revisit,
        )

        if status == "completed":
            self._state.mark_completed(run_id)
        elif status == "interrupted":
            self._state.set_interrupted(run_id)
        else:
            self._state.mark_failed(run_id)

        self.progress.update(
            count=index,
            total=total,
            percent=int(round(100.0 * index / total)) if total else 100,
            step="run_complete",
            detail=f"Run {index}/{total} finished with status={status}",
            run_id=run_id,
            algorithm_id=spec.algorithm_id,
            scene_id=spec.scene_id,
            seed=spec.seed,
            phase=payload.get("phase", ""),
            complete=False,
            completed_prior=completed_prior,
            remaining=max(0, total - index),
            current_index=index,
            resumed=resumed,
        )
        return OrchestratorResult(run_id=run_id, status=status, error_message=error_message)

    def _container_run_dir(self, spec: RunSpec) -> str:
        return f"/data/experiments/{spec.experiment_id}/{run_id_for(spec)}"

    def _start_sidecar_collectors(
        self, spec: RunSpec, artifact_dir: Path, stop_flag: Path
    ) -> None:
        run_dir = self._container_run_dir(spec)
        media_dir = f"{run_dir}/media"
        logs_dir = f"{run_dir}/logs"
        stop_container = f"{run_dir}/.collectors_stop"
        self._docker(
            f"mkdir -p {shlex.quote(media_dir)} {shlex.quote(logs_dir)} && "
            f"rm -f {shlex.quote(stop_container)}"
        )
        # Detached exec so sidecars survive after this call returns (nohup alone
        # is not enough — docker exec often reaps the process group on exit).
        # Must use system Python 3.12 — conda python3 lacks rclpy bindings.
        for script, args in (
            (
                "experiment_media_recorder.py",
                f"--out-dir {shlex.quote(media_dir)} "
                f"--stop-flag {shlex.quote(stop_container)} "
                f"--max-runtime-s {int(spec.timeout_s) + 120}",
            ),
            (
                "experiment_event_logger.py",
                f"--output {shlex.quote(logs_dir + '/events.jsonl')} --gzip "
                f"--stop-flag {shlex.quote(stop_container)} "
                f"--max-runtime-s {int(spec.timeout_s) + 120}",
            ),
        ):
            log_name = (
                "media_recorder.log"
                if "media_recorder" in script
                else "event_logger.log"
            )
            subprocess.run(
                [
                    "docker",
                    "exec",
                    "-d",
                    self.config.container_name,
                    "bash",
                    "-lc",
                    (
                        "source /opt/ros/jazzy/setup.bash && "
                        "source /opt/explorer_workspace/ros_workspace/install/setup.bash && "
                        f"/usr/bin/python3 /workspace/scripts/{script} {args} "
                        f"> {shlex.quote(logs_dir + '/' + log_name)} 2>&1"
                    ),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
        self._sidecar_stop = stop_container

    def _stop_sidecar_collectors(self, stop_flag: Path) -> None:
        stop_container = getattr(self, "_sidecar_stop", None)
        if stop_container:
            self._docker(f"touch {shlex.quote(stop_container)}", check=False)
            # Allow JPEG dump + ffmpeg finalize (can take several seconds).
            time.sleep(8.0)

    def _pull_sidecar_artifacts(self, spec: RunSpec, artifact_dir: Path) -> None:
        """Ensure media/logs exist on host (bind mount usually already synced)."""
        run_dir = self._container_run_dir(spec)
        # Copy collector log snippet if present.
        for rel in (
            "media/final_grid_map.png",
            "media/final_nav_plan.png",
            "media/map_timelapse_10x.mp4",
            "logs/events.jsonl.gz",
            "logs/events.jsonl",
            "logs/media_recorder.log",
            "logs/event_logger.log",
        ):
            host_path = artifact_dir / rel
            if host_path.is_file():
                continue
            host_path.parent.mkdir(parents=True, exist_ok=True)
            subprocess.run(
                [
                    "docker",
                    "cp",
                    f"{self.config.container_name}:{run_dir}/{rel}",
                    str(host_path),
                ],
                capture_output=True,
                check=False,
            )

    def _docker(self, script: str, *, check: bool = True) -> subprocess.CompletedProcess[str]:
        cmd = docker_exec_argv(self.config.container_name, script)
        return subprocess.run(cmd, capture_output=True, text=True, check=check)

    def _prepare_scene(self, spec: RunSpec) -> None:
        scene_path = spec.scene_path
        run_dir = self._container_run_dir(spec)
        brain_id = spec.profile.brain_id
        self._docker(
            f"mkdir -p {shlex.quote(run_dir)} && "
            f"printf %s {shlex.quote(scene_path)} > /data/selected_scene.path && "
            f"printf %s {shlex.quote(brain_id)} > /data/selected_brain.id && "
            f"printf %s {shlex.quote(str(int(spec.seed)))} > /data/spawn_seed.txt && "
            f"printf %s {shlex.quote(f'{float(spec.eval_config.fov_deg):.6g}')} > /data/eval_fov_deg && "
            f"printf %s {shlex.quote(f'{float(spec.eval_config.reveal_radius_m):.6g}')} > /data/eval_radius_m"
        )
        params_b64 = base64.b64encode(antistuck_params_yaml(spec.profile).encode("utf-8")).decode("ascii")
        self._docker(
            f"printf %s {shlex.quote(params_b64)} | base64 -d > /data/antistuck_params.yaml"
        )
        env_file = f"{run_dir}/.env"
        self._docker(
            (
                f"printf '%s\\n' "
                f"{shlex.quote(f'HABITAT_SPAWN_SEED={int(spec.seed)}')} "
                f"{shlex.quote(f'HABITAT_SENSOR_RANGE_M={float(spec.eval_config.reveal_radius_m)}')} "
                f"{shlex.quote(f'HABITAT_EVAL_FOV_DEG={float(spec.eval_config.fov_deg)}')} "
                f"{shlex.quote(f'HABITAT_EVAL_RADIUS_M={float(spec.eval_config.reveal_radius_m)}')} "
                f"{shlex.quote(f'EXPLORER_BRAIN_ID={brain_id}')} "
                f"{shlex.quote(wait_for_start_env_line(self.config.start_handshake))} "
                + "".join(f"{shlex.quote(line)} " for line in episode_env_lines())
                + f"> {shlex.quote(env_file)}"
            )
        )
        self._episode_env_file = env_file

    def _start_episode(self, spec: RunSpec) -> None:
        env_file = getattr(self, "_episode_env_file", "")
        start_cmd = build_tmux_episode_start_cmd(env_file)
        last_err = ""
        for attempt in range(1, 4):
            proc = self._docker(start_cmd, check=False)
            has = self._docker("tmux has-session -t habitat", check=False)
            if tmux_start_looks_ok(
                new_session_rc=proc.returncode, has_session_rc=has.returncode
            ):
                time.sleep(5.0)
                return
            last_err = (proc.stderr or proc.stdout or "").strip() or (
                f"new_session_rc={proc.returncode} has_session_rc={has.returncode}"
            )
            # Recover from a dead/wedged tmux server, then retry.
            self._docker(
                "tmux kill-server 2>/dev/null || true; sleep 0.5; tmux start-server",
                check=False,
            )
            time.sleep(0.5 * attempt)
        raise RuntimeError(
            f"failed to start episode tmux session after retries: {last_err}"
        )

    def _wait_for_explore_node(
        self,
        spec: RunSpec,
        *,
        index: int,
        total: int,
        timeout_s: float = 180.0,
        resumed: bool = False,
        completed_prior: int = 0,
    ) -> None:
        expected_brain = str(spec.profile.brain_id)
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if self.progress.cancel_requested():
                raise RuntimeError("ablation cancelled while waiting for explore node")
            ready = self._docker(
                "source /opt/ros/jazzy/setup.bash && "
                "source /opt/explorer_workspace/ros_workspace/install/setup.bash && "
                "ros2 param describe /explore dfs_prefer_highest_openness",
                check=False,
            )
            if ready.returncode == 0:
                brain_proc = self._docker(
                    "source /opt/ros/jazzy/setup.bash && "
                    "source /opt/explorer_workspace/ros_workspace/install/setup.bash && "
                    "ros2 param get /explore brain_id",
                    check=False,
                )
                out = (brain_proc.stdout or "") + (brain_proc.stderr or "")
                if brain_proc.returncode == 0 and expected_brain in out:
                    return
                self._report(
                    index=index,
                    total=total,
                    spec=spec,
                    step="wait_explore_node",
                    detail=f"/explore up; waiting brain_id={expected_brain}",
                    resumed=resumed,
                    completed_prior=completed_prior,
                )
            else:
                self._report(
                    index=index,
                    total=total,
                    spec=spec,
                    step="wait_explore_node",
                    detail="still waiting for /explore",
                    resumed=resumed,
                    completed_prior=completed_prior,
                )
            time.sleep(2.0)
        raise TimeoutError("explore node did not become ready within timeout")

    def _apply_profile(self, spec: RunSpec) -> None:
        """Best-effort DFS knobs. Brain is already set at launch — do not abort cell."""
        last_err = ""
        for attempt in range(1, 4):
            proc = self._docker(
                "source /opt/ros/jazzy/setup.bash && "
                "source /opt/explorer_workspace/ros_workspace/install/setup.bash && "
                f"bash /workspace/scripts/apply_exploration_profile.sh {shlex.quote(spec.profile.id)}",
                check=False,
            )
            if proc.returncode == 0:
                return
            last_err = (proc.stderr or proc.stdout or "").strip()
            time.sleep(2.0 * attempt)
        # Brain already correct at launch — never abort the cell on apply failure
        # (including transient "Node not found" when DDS briefly loses /explore).
        if not apply_profile_failure_is_fatal(brain_set_at_launch=True):
            print(
                f"[orchestrator] apply_profile soft-fail after retries "
                f"(brain={spec.profile.brain_id} set at launch): {last_err}",
                flush=True,
            )
            return
        raise RuntimeError(f"apply_exploration_profile failed: {last_err}")

    def _stop_episode(self) -> None:
        self._docker("bash /workspace/scripts/stop_sim.sh", check=False)
        # Give DDS / tmux teardown time before the next cell's start_sim.
        time.sleep(5.0)

    def _collect_metrics(
        self,
        spec: RunSpec,
        host_output: Path,
        *,
        progress_file: Path | None,
    ) -> Dict[str, Any]:
        run_dir = self._container_run_dir(spec)
        container_out = f"{run_dir}/run_metrics.json"
        container_progress = (
            f"{run_dir}/.episode_progress.json" if progress_file is not None else ""
        )
        flags = collector_script_flags(
            timeout_s=int(spec.timeout_s),
            output=container_out,
            progress_file=container_progress,
            trigger_start=self.config.start_handshake,
            success_coverage=self.config.success_coverage,
            plateau_stop_s=self.config.plateau_stop_s,
            plateau_eps=self.config.plateau_eps,
        )
        cmd = [
            "docker",
            "exec",
            self.config.container_name,
            "bash",
            "-lc",
            (
                "source /opt/ros/jazzy/setup.bash && "
                "source /opt/explorer_workspace/ros_workspace/install/setup.bash && "
                "/usr/bin/python3 /workspace/scripts/experiment_collect.py "
                f"{flags}"
            ),
        ]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

        deadline = time.time() + float(spec.timeout_s) + 120.0
        while proc.poll() is None and time.time() < deadline:
            if self.progress.cancel_requested():
                proc.kill()
                raise RuntimeError("ablation cancelled during metrics collection")
            if progress_file is not None:
                self._merge_episode_progress(progress_file, container_progress, spec)
            time.sleep(2.0)

        if proc.poll() is None:
            proc.kill()
            raise TimeoutError("experiment_collect did not finish in time")

        stdout, stderr = proc.communicate(timeout=5)
        cat = self._docker(f"cat {shlex.quote(container_out)}", check=False)
        payload: Optional[Dict[str, Any]] = None
        if cat.returncode == 0:
            try:
                loaded = json.loads(cat.stdout)
            except json.JSONDecodeError:
                loaded = None
            if isinstance(loaded, dict):
                payload = loaded
        fail_detail = (stderr or stdout or "").strip()
        fail_msg = f"experiment_collect failed: {fail_detail}"
        if proc.returncode != 0:
            if payload is None:
                raise RuntimeError(fail_msg)
            payload = dict(payload)
            payload["status"] = "error"
            if not payload.get("error_message"):
                payload["error_message"] = fail_msg
            self._write_collector_outputs(
                spec, host_output, payload, stdout=stdout, stderr=stderr
            )
            return payload
        if payload is None:
            raise RuntimeError(f"metrics file missing: {container_out}")
        self._write_collector_outputs(
            spec, host_output, payload, stdout=stdout, stderr=stderr
        )
        return payload

    def _write_collector_outputs(
        self,
        spec: RunSpec,
        host_output: Path,
        payload: Dict[str, Any],
        *,
        stdout: str,
        stderr: str,
    ) -> None:
        self._chown_run_dir(spec)
        host_output.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        collector_log = host_output.parent / "logs" / "collector.log"
        collector_log.parent.mkdir(parents=True, exist_ok=True)
        collector_log.write_text((stdout or "") + "\n" + (stderr or ""), encoding="utf-8")

    def _chown_run_dir(self, spec: RunSpec) -> None:
        """Give the host user ownership of files the (root) container wrote.

        Docker Desktop/WSL bind mounts ignore ownership; native Linux does not,
        and the host orchestrator then cannot overwrite run_metrics.json or
        write into logs/. No-op where os.getuid is unavailable (Windows).
        """
        if not hasattr(os, "getuid"):
            return
        run_dir = self._container_run_dir(spec)
        self._docker(
            f"chown -R {os.getuid()}:{os.getgid()} {shlex.quote(run_dir)} 2>/dev/null || true",
            check=False,
        )

    def _merge_episode_progress(
        self,
        host_progress: Path,
        container_progress: str,
        spec: RunSpec,
    ) -> None:
        cat = self._docker(f"cat {shlex.quote(container_progress)}", check=False)
        if cat.returncode != 0:
            return
        try:
            episode = json.loads(cat.stdout)
        except json.JSONDecodeError:
            return
        phase = str(episode.get("phase") or "")
        detail = str(episode.get("detail") or episode.get("step") or "episode running")
        current = self.progress.read()
        self.progress.update(
            phase=phase,
            detail=current.get("detail", "").split(" — ")[0] + (f" — {phase}: {detail}" if phase else f" — {detail}"),
            algorithm_id=spec.algorithm_id,
            scene_id=spec.scene_id,
            seed=spec.seed,
        )
        try:
            host_progress.write_text(cat.stdout, encoding="utf-8")
        except OSError:
            pass
