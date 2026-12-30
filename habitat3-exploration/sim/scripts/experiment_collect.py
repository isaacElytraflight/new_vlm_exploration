#!/usr/bin/env python3
"""Collect per-run metrics inside habitat3-sim while an episode runs.

Waits on exploration/status (exploration_complete) with timeout, logs /odom
trajectory and coverage_snapshot time series, then fetches privileged
get_coverage_stats via Habitat IPC.

Usage (in container):
  python3 /workspace/scripts/experiment_collect.py --timeout-s 7200 \\
      --success-coverage 0.80 --plateau-stop-s 120 --plateau-eps 0.002 \\
      --output /data/experiments/run_metrics.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from explorer_msgs.msg import ExplorationStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray

from explorer_bridge.habitat_ipc import DEFAULT_SOCKET_PATH, HabitatIpcClient, HabitatIpcError
from std_srvs.srv import Trigger


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat()


def _read_spawn_record(path: Path | None = None) -> Optional[Dict[str, Any]]:
    """World-frame spawn written by habitat_engine (not the odom origin)."""
    spawn_path = path or Path("/tmp/habitat_spawn.json")
    try:
        data = json.loads(spawn_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(data, dict):
        return None
    return data


_EXPERIMENT_IMPORTS: Optional[Dict[str, Any]] = None


def _experiment_imports() -> Dict[str, Any]:
    """experiments/ is mounted at /workspace/experiments; PYTHONPATH may omit it."""
    global _EXPERIMENT_IMPORTS
    if _EXPERIMENT_IMPORTS is not None:
        return _EXPERIMENT_IMPORTS
    try:
        from experiments.antistuck import antistuck_csv_row, load_antistuck_summary, render_antistuck_csv
        from experiments.collector_timing import collector_lag_s, coverage_samples_distance_m
        from experiments.final_label import (
            collector_exit_code,
            label_collected_run,
            status_after_coverage_ipc,
            timeout_is_startup_failure,
        )
        from experiments.plateau import PlateauTracker
    except ImportError:
        sys.path.insert(0, "/workspace")
        from experiments.antistuck import antistuck_csv_row, load_antistuck_summary, render_antistuck_csv
        from experiments.collector_timing import collector_lag_s, coverage_samples_distance_m
        from experiments.final_label import (
            collector_exit_code,
            label_collected_run,
            status_after_coverage_ipc,
            timeout_is_startup_failure,
        )
        from experiments.plateau import PlateauTracker
    _EXPERIMENT_IMPORTS = {
        "antistuck_csv_row": antistuck_csv_row,
        "load_antistuck_summary": load_antistuck_summary,
        "render_antistuck_csv": render_antistuck_csv,
        "collector_lag_s": collector_lag_s,
        "coverage_samples_distance_m": coverage_samples_distance_m,
        "collector_exit_code": collector_exit_code,
        "label_collected_run": label_collected_run,
        "status_after_coverage_ipc": status_after_coverage_ipc,
        "timeout_is_startup_failure": timeout_is_startup_failure,
        "PlateauTracker": PlateauTracker,
    }
    return _EXPERIMENT_IMPORTS


def write_episode_progress(path: Path | None, *, phase: str, detail: str) -> None:
    if path is None:
        return
    payload = {
        "phase": phase,
        "detail": detail,
        "updated_at": utc_now_iso(),
    }
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    except OSError:
        pass


class ExperimentCollector(Node):
    def __init__(
        self,
        *,
        timeout_s: float,
        sample_hz: float,
        progress_file: Path | None = None,
        trigger_start: bool = False,
        success_coverage: float = 0.80,
        plateau_stop_s: float = 120.0,
        plateau_eps: float = 0.002,
    ) -> None:
        super().__init__("experiment_collect")
        self._timeout_s = float(timeout_s)
        self._sample_period = 1.0 / max(0.1, float(sample_hz))
        self._success_coverage = float(success_coverage)
        self._stop_cause: Optional[str] = None
        self._plateau = _experiment_imports()["PlateauTracker"](
            success_coverage=self._success_coverage,
            plateau_eps=float(plateau_eps),
            plateau_stop_s=float(plateau_stop_s),
        )
        self._started_mono = time.monotonic()
        self._started_at = utc_now_iso()
        self._progress_file = progress_file
        self._trigger_start = bool(trigger_start)
        self._start_signal_sent = False
        self._saw_odom = False
        self._saw_snap = False

        self._complete = False
        self._phase = "waiting"
        self._detail = "waiting for exploration/status"
        self._termination_reason = ""
        self._distance_m = 0.0
        self._prev_xy: Optional[Tuple[float, float]] = None
        self._trajectory: List[List[float]] = []
        self._coverage_samples: List[List[float]] = []
        self._last_sample_mono = 0.0
        self._last_progress_mono = 0.0
        self._latest_cov = 0.0
        self._antistuck_csv = ""

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            ExplorationStatus, "exploration/status", self._status_cb, status_qos
        )
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(
            Float32MultiArray, "exploration/debug/coverage_snapshot", self._snap_cb, 10
        )
        write_episode_progress(
            self._progress_file,
            phase=self._phase,
            detail=self._detail,
        )

    def _status_cb(self, msg: ExplorationStatus) -> None:
        self._phase = str(msg.phase)
        self._detail = str(msg.detail)
        reason = str(getattr(msg, "termination_reason", "") or "")
        if reason:
            self._termination_reason = reason
        if bool(msg.exploration_complete):
            self._complete = True
            if not self._termination_reason:
                # Older explore builds: infer success when complete without a reason.
                self._termination_reason = "success"
        self._maybe_write_progress()

    def _odom_cb(self, msg: Odometry) -> None:
        self._saw_odom = True
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        t_s = time.monotonic() - self._started_mono
        if self._prev_xy is not None:
            dx = x - self._prev_xy[0]
            dy = y - self._prev_xy[1]
            self._distance_m += math.hypot(dx, dy)
        self._prev_xy = (x, y)
        self._trajectory.append([x, y, t_s])

    def _snap_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 4:
            return
        self._saw_snap = True
        now = time.monotonic()
        if now - self._last_sample_mono < self._sample_period:
            return
        self._last_sample_mono = now
        meters = float(msg.data[0])
        cov = float(msg.data[3])
        self._latest_cov = cov
        t_s = now - self._started_mono
        self._coverage_samples.append([t_s, meters, cov])
        self._plateau.observe(t_s, cov)

    def _maybe_write_progress(self) -> None:
        now = time.monotonic()
        if now - self._last_progress_mono < 1.0:
            return
        self._last_progress_mono = now
        write_episode_progress(
            self._progress_file,
            phase=self._phase,
            detail=self._detail,
        )

    def wait_until_done(self) -> Dict[str, Any]:
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            self._maybe_write_progress()
            elapsed = time.monotonic() - self._started_mono
            if self._complete:
                return self._build_payload(status="completed", elapsed=elapsed)
            if self._plateau.should_stop(elapsed):
                self._stop_cause = "coverage_plateau"
                self._detail = self._plateau.detail(elapsed)
                return self._build_payload(status="completed", elapsed=elapsed)
            if elapsed >= self._timeout_s:
                if _experiment_imports()["timeout_is_startup_failure"](
                    saw_odom=self._saw_odom,
                    trigger_start=self._trigger_start,
                    start_signal_sent=self._start_signal_sent,
                ):
                    return self._build_payload(
                        status="error",
                        elapsed=elapsed,
                        error_message=(
                            "startup failed: no odometry"
                            if not self._saw_odom
                            else "startup failed: exploration start not sent"
                        ),
                    )
                return self._build_payload(
                    status="timeout",
                    elapsed=elapsed,
                    error_message=f"timeout after {self._timeout_s:.0f}s (phase={self._phase})",
                )
        return self._build_payload(status="error", elapsed=0.0, error_message="rclpy shutdown")

    def _build_payload(
        self,
        *,
        status: str,
        elapsed: float,
        error_message: Optional[str] = None,
    ) -> Dict[str, Any]:
        mapped_m2 = 0.0
        gt_m2 = 0.0
        coverage_extras: Dict[str, Any] = {}
        try:
            payload_stats = HabitatIpcClient(DEFAULT_SOCKET_PATH).get_coverage_stats_payload()
            mapped_m2 = float(payload_stats["explored_m2"])
            gt_m2 = float(payload_stats["gt_m2"])
            coverage_extras = payload_stats
        except HabitatIpcError as exc:
            status = _experiment_imports()["status_after_coverage_ipc"](
                status, ipc_ok=False
            )
            error_message = f"get_coverage_stats failed: {exc}"

        spawn = _read_spawn_record()
        try:
            from coverage_run_fields import build_coverage_run_fields
        except ImportError:
            sys.path.insert(0, "/workspace/scripts")
            from coverage_run_fields import build_coverage_run_fields
        cov_fields = build_coverage_run_fields(
            mapped_m2=mapped_m2,
            gt_m2=gt_m2,
            extras=coverage_extras,
            spawn_record=spawn,
        )
        final_cov = self._latest_cov
        if gt_m2 > 0.0:
            final_cov = float(cov_fields["final_coverage"])
        summary_path = Path("/tmp/antistuck_summary.json")
        summary_text = ""
        # explore_node writes the summary right before publishing the terminal
        # status. A plateau stop does not wait: the node is still running.
        attempts = 10 if self._complete else 1
        for attempt in range(attempts):
            try:
                summary_text = summary_path.read_text(encoding="utf-8")
            except OSError:
                summary_text = ""
            if summary_text.strip() or attempt + 1 == attempts:
                break
            time.sleep(0.3)
        tools = _experiment_imports()
        summary = tools["load_antistuck_summary"](summary_text)
        try:
            explore_summary_raw = json.loads(summary_text) if summary_text.strip() else {}
        except json.JSONDecodeError:
            explore_summary_raw = {}
        node_reason = str(self._termination_reason or "")
        if summary.get("termination_reason"):
            node_reason = str(summary["termination_reason"]) or node_reason
        raw_status = status
        # Plateau passes raw status (completed, unless coverage stats already
        # failed and flipped it to error) and node_reason coverage_plateau_stop.
        # final_label is the only promotion to success. stop_cause stays
        # coverage_plateau.
        status, reason, node_reason, timed_out = tools["label_collected_run"](
            node_reason,
            raw_status,
            float(final_cov),
            float(self._distance_m),
            float(self._success_coverage),
            stop_cause=self._stop_cause,
        )
        if status == "completed" and raw_status == "timeout":
            # A finished time-limit episode is not an infrastructure error.
            if error_message and str(error_message).startswith("timeout after"):
                error_message = None
        csv_row = tools["antistuck_csv_row"](
            summary,
            final_coverage=float(final_cov),
            termination_reason=reason,
            node_termination_reason=node_reason,
        )
        self._antistuck_csv = tools["render_antistuck_csv"](csv_row)
        return {
            "status": status,
            "error_message": error_message,
            "termination_reason": reason,
            "node_termination_reason": node_reason,
            "timed_out": bool(timed_out),
            "stop_cause": self._stop_cause,
            "false_unreachable_count": csv_row["false_unreachable_count"],
            "stuck_events": csv_row["stuck_events"],
            "recovery_success": csv_row["recovery_success"],
            # Full explore_node summary (includes grid-map split counters).
            "explore_summary": explore_summary_raw,
            "started_at": self._started_at,
            "finished_at": utc_now_iso(),
            "duration_s": float(elapsed),
            "distance_m": float(self._distance_m),
            "mapped_m2": mapped_m2,
            "gt_m2": gt_m2,
            "final_coverage": float(final_cov),
            "gt_m2_total": cov_fields["gt_m2_total"],
            "final_coverage_total": cov_fields["final_coverage_total"],
            "gt_reachable_only": cov_fields["gt_reachable_only"],
            "spawn_island": cov_fields["spawn_island"],
            "spawn_island_area_m2": cov_fields["spawn_island_area_m2"],
            "spawn_island_mean_y": cov_fields["spawn_island_mean_y"],
            "spawn_largest_ground_island": cov_fields["spawn_largest_ground_island"],
            "coverage_definition": "privileged_traversable_fraction",
            "spawn_habitat": spawn,
            "phase": self._phase,
            "detail": self._detail,
            "coverage_samples": self._coverage_samples,
            "trajectory": self._trajectory,
            "start_signal_sent": bool(self._start_signal_sent),
            "collector_lag_s": (
                tools["collector_lag_s"](explore_summary_raw.get("episode_wall_s"), elapsed)
                if isinstance(explore_summary_raw, dict)
                and "episode_wall_s" in explore_summary_raw
                else None
            ),
            "coverage_samples_distance_m": tools["coverage_samples_distance_m"](self._coverage_samples),
            "coverage_bar_reached_t_s": self._plateau.coverage_bar_reached_t_s,
            "coverage_peak_t_s": self._plateau.coverage_peak_t_s,
        }

    def arm_start_handshake(self, *, ready_timeout_s: float = 60.0) -> None:
        """Wait for odom + coverage, reset meters, then call /exploration/start."""
        if not self._trigger_start:
            return
        deadline = time.monotonic() + float(ready_timeout_s)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self._saw_odom and self._saw_snap:
                break
        if not (self._saw_odom and self._saw_snap):
            self.get_logger().error(
                "Timed out waiting for /odom and coverage_snapshot before start"
            )
        self._call_trigger("/coverage_metrics/reset")
        self._distance_m = 0.0
        self._prev_xy = None
        self._trajectory = []
        self._coverage_samples = []
        self._last_sample_mono = 0.0
        self._plateau.reset()
        self._stop_cause = None
        self._started_mono = time.monotonic()
        self._start_signal_sent = self._call_trigger("/exploration/start")

    def _call_trigger(self, service_name: str, timeout_s: float = 60.0) -> bool:
        client = self.create_client(Trigger, service_name)
        if not client.wait_for_service(timeout_sec=timeout_s):
            self.get_logger().error(f"Service {service_name} not available")
            return False
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_s)
        if not future.done() or future.result() is None:
            self.get_logger().error(f"Service {service_name} call failed")
            return False
        return bool(future.result().success)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Collect experiment run metrics.")
    parser.add_argument("--timeout-s", type=float, default=7200.0)
    parser.add_argument("--success-coverage", type=float, default=0.80)
    parser.add_argument("--plateau-stop-s", type=float, default=120.0)
    parser.add_argument("--plateau-eps", type=float, default=0.002)
    parser.add_argument("--sample-hz", type=float, default=2.0)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--progress-file",
        type=Path,
        default=None,
        help="Episode phase JSON for Elytra ablation progress",
    )
    parser.add_argument(
        "--trigger-start",
        action="store_true",
        help="Reset coverage meters and call /exploration/start before recording",
    )
    args = parser.parse_args(argv)

    args.output.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = ExperimentCollector(
        timeout_s=args.timeout_s,
        sample_hz=args.sample_hz,
        progress_file=args.progress_file,
        trigger_start=args.trigger_start,
        success_coverage=args.success_coverage,
        plateau_stop_s=args.plateau_stop_s,
        plateau_eps=args.plateau_eps,
    )
    try:
        node.arm_start_handshake()
        payload = node.wait_until_done()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    args.output.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    csv_path = args.output.with_name("antistuck_summary.csv")
    if node._antistuck_csv:
        csv_path.write_text(node._antistuck_csv, encoding="utf-8")
    print(json.dumps({"status": payload["status"], "output": str(args.output)}))
    return _experiment_imports()["collector_exit_code"](payload["status"])


if __name__ == "__main__":
    raise SystemExit(main())
