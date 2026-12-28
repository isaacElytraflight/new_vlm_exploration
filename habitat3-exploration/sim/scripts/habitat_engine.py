#!/usr/bin/env python3
"""Habitat sim engine with Unix-socket JSON-line IPC (no ROS dependencies).

Commands (one JSON object per line):
  {"cmd": "get_obs"}
  {"cmd": "get_pose"}
  {"cmd": "get_map"}
  {"cmd": "get_floor_area"}
  {"cmd": "get_coverage_stats"}
  {"cmd": "find_path_odom", "robot_x": 0.0, "robot_y": 0.0, "goal_x": 1.0, "goal_y": 0.0}
  {"cmd": "step", "action": "move_forward", "count": 1}
  {"cmd": "reset"}
  {"cmd": "shutdown"}
"""

from __future__ import annotations

import base64
import json
import os
import signal
import socket
import sys
import threading
from typing import Any, Dict, Optional, Tuple

import math

import habitat_sim
import magnum as mn
import numpy as np

from explored_map import compute_revealed_grid
from navmesh_frames import odom_delta_to_habitat_dxz
from floor_constraint import (
    DEFAULT_AGENT_MAX_CLIMB,
    DEFAULT_GROUND_ISLAND_BAND_M,
    DEFAULT_MIN_ISLAND_AREA_M2,
    DEFAULT_SPAWN_CLEARANCE_M,
    IslandInfo,
    SpawnSample,
    env_flag_enabled,
    select_spawn_for_seed,
    select_spawn_island,
    select_spawn_with_clearance,
    summarize_islands,
    yaw_to_habitat_quat_coeffs,
)
from reachable_coverage import (
    coverage_cell_counts,
    dilate_mask_8,
    reachable_navigable_mask,
)

MAP_METERS_PER_PIXEL = float(os.environ.get("HABITAT_MAP_RESOLUTION", "0.05"))
# Sensor range for the incremental "explored" map reveal. Frontiers appear at
# this boundary, so it must be > the frontier filter min radius (1.0 m).
SENSOR_RANGE_M = float(os.environ.get("HABITAT_SENSOR_RANGE_M", "4.0"))
# Stair risers stay connected at Habitat's default climb (0.2); 0.15 splits floors.
AGENT_MAX_CLIMB = float(os.environ.get("HABITAT_AGENT_MAX_CLIMB", str(DEFAULT_AGENT_MAX_CLIMB)))
GROUND_MIN_ISLAND_AREA = float(
    os.environ.get("HABITAT_GROUND_MIN_ISLAND_AREA", str(DEFAULT_MIN_ISLAND_AREA_M2))
)
GROUND_ISLAND_BAND_M = float(
    os.environ.get("HABITAT_GROUND_ISLAND_BAND_M", str(DEFAULT_GROUND_ISLAND_BAND_M))
)
SPAWN_LARGEST_GROUND_ISLAND = env_flag_enabled(
    "HABITAT_SPAWN_LARGEST_GROUND_ISLAND", default=True
)
GT_REACHABLE_ONLY = env_flag_enabled("HABITAT_GT_REACHABLE_ONLY", default=True)
SPAWN_CLEARANCE_M = float(
    os.environ.get("HABITAT_SPAWN_CLEARANCE_M", str(DEFAULT_SPAWN_CLEARANCE_M))
)
SPAWN_SAMPLE_TRIES = max(1, int(os.environ.get("HABITAT_SPAWN_SAMPLE_TRIES", "40")))
LOCK_GROUND_FLOOR = os.environ.get("HABITAT_LOCK_GROUND_FLOOR", "1").strip().lower() not in {
    "0",
    "false",
    "no",
    "off",
}

SCENE = os.environ.get(
    "HABITAT_SCENE",
    "/data/scene_datasets/mp3d/JmbYfDe2QKZ/JmbYfDe2QKZ.glb",
)
SOCKET_PATH = os.environ.get("HABITAT_ENGINE_SOCKET", "/tmp/habitat_engine.sock")

_running = True


def _read_text_setting(path: str, env_key: str) -> str:
    """Prefer the bind-mounted file the orchestrator writes, then the env."""
    if os.path.isfile(path):
        try:
            text = open(path, encoding="utf-8").read().strip()
        except OSError:
            text = ""
        if text:
            return text
    return os.environ.get(env_key, "").strip()


def _read_spawn_seed() -> Optional[int]:
    raw = _read_text_setting("/data/spawn_seed.txt", "HABITAT_SPAWN_SEED")
    if not raw:
        return None
    try:
        return int(raw)
    except ValueError:
        print(f"Warning: invalid spawn seed {raw!r}; ignoring", file=sys.stderr)
        return None


def _read_float_setting(path: str, env_key: str, default: float) -> float:
    raw = _read_text_setting(path, env_key)
    if not raw:
        return float(default)
    try:
        return float(raw)
    except ValueError:
        print(f"Warning: invalid {env_key}={raw!r}; using {default}", file=sys.stderr)
        return float(default)


def _handle_stop(signum, frame) -> None:
    global _running
    _running = False


def make_sim() -> habitat_sim.Simulator:
    sim_cfg = habitat_sim.SimulatorConfiguration()
    sim_cfg.scene_id = SCENE
    sim_cfg.enable_physics = True
    sim_cfg.load_semantic_mesh = False
    sim_cfg.gpu_device_id = int(os.environ.get("HABITAT_GPU_DEVICE_ID", "0"))

    rgb = habitat_sim.CameraSensorSpec()
    rgb.uuid = "rgb"
    rgb.sensor_type = habitat_sim.SensorType.COLOR
    rgb.resolution = [480, 640]
    rgb.position = [0.0, 0.1, 0.0]

    depth = habitat_sim.CameraSensorSpec()
    depth.uuid = "depth"
    depth.sensor_type = habitat_sim.SensorType.DEPTH
    depth.resolution = [480, 640]
    depth.position = [0.0, 0.1, 0.0]
    # Far plane above room-scale walls; voids saturate near far → NaN in scan path.
    depth.near = 0.1
    depth.far = 50.0

    birdseye = habitat_sim.CameraSensorSpec()
    birdseye.uuid = "birdseye"
    birdseye.sensor_type = habitat_sim.SensorType.COLOR
    birdseye.resolution = [480, 640]
    # Gazebo-style chase cam: elevated and behind the agent (+Z), pitched down.
    birdseye.position = [0.0, 3.5, 2.5]
    pitch_rad = math.radians(-35.0)
    birdseye.orientation = mn.Vector3(pitch_rad, 0.0, 0.0)

    agent_cfg = habitat_sim.agent.AgentConfiguration()
    agent_cfg.sensor_specifications = [rgb, depth, birdseye]

    # Explicit actuation so move_backward is available alongside defaults.
    agent_cfg.action_space = {
        "move_forward": habitat_sim.agent.ActionSpec(
            "move_forward",
            habitat_sim.agent.ActuationSpec(amount=0.25),
        ),
        "move_backward": habitat_sim.agent.ActionSpec(
            "move_backward",
            habitat_sim.agent.ActuationSpec(amount=0.25),
        ),
        "turn_left": habitat_sim.agent.ActionSpec(
            "turn_left",
            habitat_sim.agent.ActuationSpec(amount=10.0),
        ),
        "turn_right": habitat_sim.agent.ActionSpec(
            "turn_right",
            habitat_sim.agent.ActuationSpec(amount=10.0),
        ),
    }

    return habitat_sim.Simulator(habitat_sim.Configuration(sim_cfg, [agent_cfg]))


def _sample_island_infos(pathfinder, *, samples: int = 4000) -> list[IslandInfo]:
    pairs = []
    areas: Dict[int, float] = {}
    n_islands = int(pathfinder.num_islands)
    for idx in range(n_islands):
        areas[idx] = float(pathfinder.island_area(idx))
    for _ in range(max(1, samples)):
        point = pathfinder.get_random_navigable_point(max_tries=100)
        if not np.isfinite(point).all():
            continue
        idx = int(pathfinder.get_island(point))
        if idx < 0:
            continue
        pairs.append((idx, float(point[1])))
    return summarize_islands(pairs, areas)


def apply_ground_floor_constraints(sim: habitat_sim.Simulator, *, spawn_seed: Optional[int] = None) -> int:
    """Rebake navmesh to disconnect stairs and spawn on the ground-floor island.

    ``pathfinder.seed`` reshuffles the candidate cloud. The pose itself is then
    chosen from that cloud by ``select_spawn_for_seed``, so two seeds do not
    both keep the first point that clears HABITAT_SPAWN_CLEARANCE_M.

    Returns the selected island index.
    """
    pathfinder = sim.pathfinder
    if not pathfinder.is_loaded:
        raise RuntimeError("pathfinder not loaded")

    settings = habitat_sim.NavMeshSettings()
    settings.set_defaults()
    settings.agent_max_climb = float(AGENT_MAX_CLIMB)
    if not sim.recompute_navmesh(pathfinder, settings):
        raise RuntimeError(
            f"recompute_navmesh failed (agent_max_climb={AGENT_MAX_CLIMB})"
        )

    # Island labeling burns thousands of pathfinder samples. Re-seed immediately
    # before the spawn cloud so the cloud itself depends on HABITAT_SPAWN_SEED.
    islands = _sample_island_infos(pathfinder)
    island = select_spawn_island(
        islands,
        min_area=GROUND_MIN_ISLAND_AREA,
        band_m=GROUND_ISLAND_BAND_M,
        largest_ground=SPAWN_LARGEST_GROUND_ISLAND,
    )
    chosen_info = next((i for i in islands if i.index == island), None)

    if spawn_seed is not None:
        pathfinder.seed(int(spawn_seed))

    samples: list[SpawnSample] = []
    for _ in range(SPAWN_SAMPLE_TRIES):
        point = pathfinder.get_random_navigable_point(
            max_tries=200, island_index=island
        )
        if not np.isfinite(point).all():
            continue
        clearance = float(pathfinder.distance_to_closest_obstacle(point))
        samples.append(
            SpawnSample(
                x=float(point[0]),
                y=float(point[1]),
                z=float(point[2]),
                clearance_m=clearance,
            )
        )
    if not samples:
        raise RuntimeError(f"failed to sample spawn on ground island {island}")

    if spawn_seed is None:
        picked = select_spawn_with_clearance(samples, min_clearance_m=SPAWN_CLEARANCE_M)
        yaw = 0.0
    else:
        picked, yaw = select_spawn_for_seed(
            samples, int(spawn_seed), min_clearance_m=SPAWN_CLEARANCE_M
        )
    spawn = np.array([picked.x, picked.y, picked.z], dtype=np.float32)

    agent = sim.get_agent(0)
    state = agent.get_state()
    state.position = spawn
    # set_state expects (x, y, z, w). A Magnum quaternion is not subscriptable.
    state.rotation = np.array(yaw_to_habitat_quat_coeffs(yaw), dtype=np.float32)
    agent.set_state(state)
    spawn_record = {
        "seed": None if spawn_seed is None else int(spawn_seed),
        "x": float(picked.x),
        "y": float(picked.y),
        "z": float(picked.z),
        "yaw_rad": float(yaw),
        "clearance_m": float(picked.clearance_m),
        "island": int(island),
        "island_area_m2": None if chosen_info is None else float(chosen_info.area),
        "island_mean_y": None if chosen_info is None else float(chosen_info.mean_y),
        "spawn_largest_ground_island": bool(SPAWN_LARGEST_GROUND_ISLAND),
        "gt_reachable_only": bool(GT_REACHABLE_ONLY),
    }
    try:
        with open("/tmp/habitat_spawn.json", "w", encoding="utf-8") as fh:
            json.dump(spawn_record, fh)
    except OSError as exc:
        print(f"Warning: could not write spawn record: {exc}", file=sys.stderr)
    print(
        f"Ground-floor lock: island={island} climb={AGENT_MAX_CLIMB} "
        f"seed={spawn_seed} clearance={picked.clearance_m:.2f}m "
        f"(min={SPAWN_CLEARANCE_M}) "
        f"spawn=({picked.x:.2f}, {picked.y:.2f}, {picked.z:.2f}) "
        f"yaw={yaw:.2f}rad "
        f"largest_ground={int(SPAWN_LARGEST_GROUND_ISLAND)} "
        f"band={GROUND_ISLAND_BAND_M:.2f}m"
    )
    return island


class HabitatEngine:
    def __init__(self) -> None:
        if not os.path.exists(SCENE):
            raise SystemExit(f"Scene not found: {SCENE} — run download_data.sh first.")
        self._spawn_seed = _read_spawn_seed()
        # Thesis Ch. 4: privileged 5 m, 90° reveal. Decoupled from /grid_map.
        self._eval_radius_m = _read_float_setting(
            "/data/eval_radius_m", "HABITAT_EVAL_RADIUS_M", 5.0
        )
        self._eval_fov_deg = _read_float_setting(
            "/data/eval_fov_deg", "HABITAT_EVAL_FOV_DEG", 90.0
        )
        self._sim = make_sim()
        if LOCK_GROUND_FLOOR:
            apply_ground_floor_constraints(self._sim, spawn_seed=self._spawn_seed)
        self._collided = False
        self._last_obs: Dict[str, Any] = self._sim.get_sensor_observations()
        if self._last_obs:
            self._collided = False
        # Accumulated mask of navmesh cells the agent has observed so far.
        self._explored: Optional[np.ndarray] = None
        # Paper-eval mask only (navigable cells inside the privileged FOV).
        self._eval_explored: Optional[np.ndarray] = None

        # Habitat-sim is not thread-safe: all sim/pathfinder access uses this lock.
        self._sim_lock = threading.RLock()
        self._odom_origin: Optional[Tuple[float, float, float]] = None
        self.capture_odom_origin()
        # Cached navmesh top-down (expensive); reused until agent floor height changes.
        self._nav_cache: Optional[np.ndarray] = None
        self._nav_height: Optional[float] = None
        self._nav_origin_x = 0.0
        self._nav_origin_y = 0.0
        self._gt_m2_cache: Optional[float] = None
        self._spawn_habitat_xyz: Optional[Tuple[float, float, float]] = None
        self._spawn_island: Optional[int] = None
        self._spawn_island_area_m2: Optional[float] = None
        self._spawn_island_mean_y: Optional[float] = None
        self._record_spawn_locked()
        # Latest coverage snapshot for non-blocking IPC reads.
        self._coverage_cache: Optional[Tuple[float, float, float]] = None
        self._coverage_extras: Dict[str, Any] = {}
        self._coverage_stop = threading.Event()
        self._coverage_thread = threading.Thread(
            target=self._coverage_loop,
            name="habitat-coverage",
            daemon=True,
        )
        self._coverage_thread.start()

    def close(self) -> None:
        self._coverage_stop.set()
        if self._coverage_thread.is_alive():
            self._coverage_thread.join(timeout=2.0)
        with self._sim_lock:
            self._sim.close()

    def reset(self) -> None:
        with self._sim_lock:
            self._sim.reset()
            if LOCK_GROUND_FLOOR:
                apply_ground_floor_constraints(self._sim, spawn_seed=self._spawn_seed)
            self._last_obs = self._sim.get_sensor_observations()
            self._collided = False
            self._explored = None
            self._eval_explored = None
            self._nav_cache = None
            self._nav_height = None
            self._gt_m2_cache = None
            self._coverage_cache = None
            self._coverage_extras = {}
            self._record_spawn_locked()
            self._odom_origin = self._pose_ros_locked()

    def get_obs(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, bool]:
        with self._sim_lock:
            rgb = self._last_obs.get("rgb")
            depth = self._last_obs.get("depth")
            birdseye = self._last_obs.get("birdseye")
            if rgb is None or depth is None or birdseye is None:
                obs = self._sim.get_sensor_observations()
                rgb = obs.get("rgb")
                depth = obs.get("depth")
                birdseye = obs.get("birdseye")
            collided = self._collided
        rgb_arr = np.ascontiguousarray(rgb[..., :3], dtype=np.uint8)
        depth_arr = np.ascontiguousarray(depth.squeeze(), dtype=np.float32)
        birdseye_arr = np.ascontiguousarray(birdseye[..., :3], dtype=np.uint8)
        return rgb_arr, depth_arr, birdseye_arr, collided

    def step(self, action: str, count: int) -> Tuple[bool, int]:
        allowed = {"move_forward", "move_backward", "turn_left", "turn_right"}
        if action not in allowed:
            raise ValueError(f"unknown action {action!r}")
        completed = 0
        collided = False
        with self._sim_lock:
            for _ in range(max(0, int(count))):
                obs = self._sim.step(action)
                self._last_obs = obs
                collided = bool(obs.get("collided", False))
                self._collided = collided
                completed += 1
        return collided, completed

    def get_pose(self) -> Tuple[float, float, float]:
        """Return (x, y, yaw_rad) in ROS plan frame (X forward at spawn, Y left)."""
        with self._sim_lock:
            return self._pose_ros_locked()

    def capture_odom_origin(self) -> None:
        """Remember the spawn pose the bridge uses as odom (0, 0)."""
        with self._sim_lock:
            x, y, yaw = self._pose_ros_locked()
            self._odom_origin = (x, y, yaw)

    def _pose_ros_locked(self) -> Tuple[float, float, float]:
        """Privileged pose in the same axes as ``get_pose``. Caller holds the lock."""
        state = self._sim.get_agent(0).get_state()
        pos = state.position
        rot = state.rotation
        if not isinstance(rot, mn.Quaternion):
            rot = mn.Quaternion(
                mn.Vector3(float(rot.x), float(rot.y), float(rot.z)), float(rot.w)
            )
        forward = rot.transform_vector_normalized(mn.Vector3(0.0, 0.0, -1.0))
        ros_x = -float(pos[2])
        ros_y = -float(pos[0])
        yaw = float(np.arctan2(-float(forward.x), -float(forward.z)))
        return ros_x, ros_y, yaw

    def find_path_odom(
        self, robot_x: float, robot_y: float, goal_x: float, goal_y: float
    ) -> Tuple[bool, float]:
        """Navmesh geodesic from the live agent to an odom-frame frontier.

        The start is the agent's Habitat position (not the odom estimate). The
        goal is that position plus the odom delta, so a false "unreachable"
        verdict can be checked against the true navmesh.
        """
        with self._sim_lock:
            if self._odom_origin is None:
                raise RuntimeError("odom origin not captured")
            _ox, _oy, oyaw = self._odom_origin
            dhx, dhz = odom_delta_to_habitat_dxz(
                float(goal_x) - float(robot_x),
                float(goal_y) - float(robot_y),
                float(oyaw),
            )
            start = np.array(self._sim.get_agent(0).get_state().position, dtype=np.float32)
            end = start.copy()
            end[0] = float(start[0]) + float(dhx)
            end[2] = float(start[2]) + float(dhz)
            pf = self._sim.pathfinder
            if not pf.is_loaded:
                raise RuntimeError("pathfinder not loaded")
            start_s = np.array(pf.snap_point(start), dtype=np.float32)
            end_s = np.array(pf.snap_point(end), dtype=np.float32)
            path = habitat_sim.ShortestPath()
            path.requested_start = start_s
            path.requested_end = end_s
            found = bool(pf.find_path(path))
            dist = float(path.geodesic_distance) if found else -1.0
            reachable = found and math.isfinite(dist) and dist >= 0.0
            return reachable, dist if reachable else -1.0

    def _ensure_nav_cache_locked(self) -> Tuple[np.ndarray, float, float]:
        """Refresh cached pathfinder top-down if floor height changed. Holds lock."""
        pf = self._sim.pathfinder
        if not pf.is_loaded:
            raise RuntimeError("pathfinder not loaded")
        pos = self._sim.get_agent(0).get_state().position
        height = float(pos[1])
        if (
            self._nav_cache is None
            or self._nav_height is None
            or abs(height - self._nav_height) > 0.05
        ):
            top_down = pf.get_topdown_view(MAP_METERS_PER_PIXEL, height)
            self._nav_cache = np.asarray(top_down, dtype=bool).copy()
            self._nav_height = height
            lower, _upper = pf.get_bounds()
            self._nav_origin_x = float(lower[0])
            self._nav_origin_y = float(lower[2])
            self._gt_m2_cache = None  # recompute GT for this slice
        assert self._nav_cache is not None
        return self._nav_cache, self._nav_origin_x, self._nav_origin_y

    def _record_spawn_locked(self) -> None:
        """Remember the episode spawn pose and chosen island. Caller holds the lock."""
        pos = self._sim.get_agent(0).get_state().position
        self._spawn_habitat_xyz = (float(pos[0]), float(pos[1]), float(pos[2]))
        self._spawn_island = None
        self._spawn_island_area_m2 = None
        self._spawn_island_mean_y = None
        try:
            with open("/tmp/habitat_spawn.json", encoding="utf-8") as fh:
                rec = json.load(fh)
        except (OSError, json.JSONDecodeError, TypeError):
            rec = None
        if isinstance(rec, dict):
            if rec.get("island") is not None:
                try:
                    self._spawn_island = int(rec["island"])
                except (TypeError, ValueError):
                    self._spawn_island = None
            if rec.get("island_area_m2") is not None:
                try:
                    self._spawn_island_area_m2 = float(rec["island_area_m2"])
                except (TypeError, ValueError):
                    self._spawn_island_area_m2 = None
            if rec.get("island_mean_y") is not None:
                try:
                    self._spawn_island_mean_y = float(rec["island_mean_y"])
                except (TypeError, ValueError):
                    self._spawn_island_mean_y = None

    def _spawn_grid_cell_locked(
        self, origin_x: float, origin_y: float
    ) -> Tuple[int, int]:
        """Spawn cell in the top-down slice (row=z, col=x). Caller holds the lock."""
        if self._spawn_habitat_xyz is None:
            pos = self._sim.get_agent(0).get_state().position
            sx, sz = float(pos[0]), float(pos[2])
        else:
            sx, _sy, sz = self._spawn_habitat_xyz
        col = int((sx - origin_x) / MAP_METERS_PER_PIXEL)
        row = int((sz - origin_y) / MAP_METERS_PER_PIXEL)
        return row, col

    def _gt_navigable_mask_locked(
        self, navigable: np.ndarray, origin_x: float, origin_y: float
    ) -> np.ndarray:
        """Scoring mask: spawn-connected navigable cells when the toggle is on."""
        nav = np.asarray(navigable, dtype=bool)
        if not GT_REACHABLE_ONLY:
            return nav
        row, col = self._spawn_grid_cell_locked(origin_x, origin_y)
        mask = reachable_navigable_mask(nav, row, col)
        if not np.any(mask):
            return nav
        return mask

    def _floor_area_from_navigable(self, navigable: np.ndarray) -> float:
        dilated = dilate_mask_8(navigable)
        walls = dilated & (~np.asarray(navigable, dtype=bool))
        return float(np.count_nonzero(np.asarray(navigable, dtype=bool) | walls)) * (
            MAP_METERS_PER_PIXEL ** 2
        )

    def get_map(self) -> Tuple[np.ndarray, float, float, float]:
        """Return (grid int8 HxW, resolution, origin_x, origin_y).

        The grid is an *incrementally revealed* occupancy map: FREE(0) /
        OCCUPIED(100) for cells the agent has observed, UNKNOWN(-1) otherwise.
        This is what makes frontier detection possible (vs. the raw navmesh,
        which is fully known and therefore frontier-free)."""
        with self._sim_lock:
            navigable, origin_x, origin_y = self._ensure_nav_cache_locked()
            pos = self._sim.get_agent(0).get_state().position
            agent_col = (float(pos[0]) - origin_x) / MAP_METERS_PER_PIXEL
            agent_row = (float(pos[2]) - origin_y) / MAP_METERS_PER_PIXEL
            radius_px = SENSOR_RANGE_M / MAP_METERS_PER_PIXEL
            explored_in = None if self._explored is None else self._explored.copy()
            nav_copy = navigable.copy()

        # Reveal flood-fill off the sim lock so motion can proceed.
        grid, explored_out = compute_revealed_grid(
            nav_copy, explored_in, agent_col, agent_row, radius_px
        )
        with self._sim_lock:
            self._explored = explored_out
        return grid, MAP_METERS_PER_PIXEL, origin_x, origin_y

    def get_floor_area(self) -> Tuple[float, float]:
        """Return (mappable_area_m2, meters_per_pixel) from navmesh top-down.

        Area = (navigable floor + adjacent wall cells) × mpp² so coverage GT
        matches Habitat revealed free+occupied cells (not laser /grid_map).
        """
        with self._sim_lock:
            navigable, origin_x, origin_y = self._ensure_nav_cache_locked()
            if self._gt_m2_cache is None:
                scoring = self._gt_navigable_mask_locked(navigable, origin_x, origin_y)
                self._gt_m2_cache = self._floor_area_from_navigable(scoring)
            return float(self._gt_m2_cache), MAP_METERS_PER_PIXEL

    def _agent_heading_grid(self) -> Tuple[np.ndarray, float, float]:
        """Agent position plus forward in grid axes (column=x, row=z). Holds no lock."""
        state = self._sim.get_agent(0).get_state()
        rot = state.rotation
        if not isinstance(rot, mn.Quaternion):
            rot = mn.Quaternion(
                mn.Vector3(float(rot.x), float(rot.y), float(rot.z)), float(rot.w)
            )
        forward = rot.transform_vector_normalized(mn.Vector3(0.0, 0.0, -1.0))
        return state.position, float(forward.x), float(forward.z)

    def _compute_coverage_snapshot(self) -> Tuple[float, float, float]:
        """Privileged thesis coverage: traversable seen / traversable total.

        Reveal is a  ``_eval_radius_m`` disc or ``_eval_fov_deg`` sector around
        the ground-truth pose, wall-occluded, and is not the perception map.
        """
        with self._sim_lock:
            navigable, origin_x, origin_y = self._ensure_nav_cache_locked()
            pos, heading_col, heading_row = self._agent_heading_grid()
            nav_copy = navigable.copy()
            explored_in = (
                None if self._eval_explored is None else self._eval_explored.copy()
            )
            agent_col = (float(pos[0]) - origin_x) / MAP_METERS_PER_PIXEL
            agent_row = (float(pos[2]) - origin_y) / MAP_METERS_PER_PIXEL
            radius_px = float(self._eval_radius_m) / MAP_METERS_PER_PIXEL
            fov = float(self._eval_fov_deg)

        _grid, explored_out = compute_revealed_grid(
            nav_copy,
            explored_in,
            agent_col,
            agent_row,
            radius_px,
            fov_deg=fov,
            heading_col=heading_col,
            heading_row=heading_row,
        )
        with self._sim_lock:
            self._eval_explored = explored_out
        spawn_row, spawn_col = 0, 0
        with self._sim_lock:
            spawn_row, spawn_col = self._spawn_grid_cell_locked(origin_x, origin_y)
            extras_base = {
                "gt_reachable_only": bool(GT_REACHABLE_ONLY),
                "spawn_island": self._spawn_island,
                "spawn_island_area_m2": self._spawn_island_area_m2,
                "spawn_island_mean_y": self._spawn_island_mean_y,
                "spawn_largest_ground_island": bool(SPAWN_LARGEST_GROUND_ISLAND),
            }
        revealed_cells, total_cells, revealed_total, total_all = coverage_cell_counts(
            explored_out,
            nav_copy,
            spawn_row=spawn_row,
            spawn_col=spawn_col,
            reachable_only=bool(GT_REACHABLE_ONLY),
        )
        mpp = MAP_METERS_PER_PIXEL
        cell_m2 = mpp * mpp
        extras_base["gt_m2_total"] = float(total_all * cell_m2)
        extras_base["mapped_m2_total"] = float(revealed_total * cell_m2)
        self._coverage_extras = extras_base
        return float(revealed_cells * cell_m2), float(total_cells * cell_m2), float(mpp)

    def get_coverage_stats(self) -> Tuple[float, float, float]:
        """Return latest (explored_m2, gt_m2, mpp) without blocking on a full recalc.

        A background thread continuously refreshes ``_coverage_cache``. IPC callers
        get the last finished snapshot immediately so the accept loop stays free
        for step/get_obs. First call may compute once if the cache is still empty.
        """
        cached = self._coverage_cache
        if cached is not None:
            return cached
        # Cold start: one synchronous compute so callers never see zeros.
        snap = self._compute_coverage_snapshot()
        self._coverage_cache = snap
        return snap

    def _coverage_loop(self) -> None:
        """Persistent worker: recalc coverage, publish cache, repeat when done."""
        print("Coverage worker started (async cache; IPC get_coverage_stats is non-blocking)")
        while _running and not self._coverage_stop.is_set():
            try:
                snap = self._compute_coverage_snapshot()
                self._coverage_cache = snap
            except Exception as exc:
                print(f"Coverage worker error: {exc}", file=sys.stderr)
            # Yield so step/get_obs can take the lock between iterations.
            self._coverage_stop.wait(0.05)


def _encode_obs_response(engine: HabitatEngine) -> Dict[str, Any]:
    rgb, depth, birdseye, collided = engine.get_obs()
    return {
        "ok": True,
        "rgb_b64": base64.b64encode(rgb.tobytes()).decode("ascii"),
        "rgb_shape": list(rgb.shape),
        "depth_b64": base64.b64encode(depth.tobytes()).decode("ascii"),
        "depth_shape": list(depth.shape),
        "birdseye_b64": base64.b64encode(birdseye.tobytes()).decode("ascii"),
        "birdseye_shape": list(birdseye.shape),
        "collided": collided,
    }


def _handle_request(engine: HabitatEngine, payload: Dict[str, Any]) -> Dict[str, Any]:
    cmd = payload.get("cmd")
    if cmd == "get_obs":
        return _encode_obs_response(engine)
    if cmd == "get_obs_and_pose":
        # Single request so depth and privileged pose cannot diverge across IPC calls.
        try:
            out = _encode_obs_response(engine)
            x, y, yaw = engine.get_pose()
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
        out["x"] = x
        out["y"] = y
        out["yaw_rad"] = yaw
        return out
    if cmd == "get_pose":
        try:
            x, y, yaw = engine.get_pose()
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
        return {"ok": True, "x": x, "y": y, "yaw_rad": yaw}
    if cmd == "get_map":
        try:
            grid, resolution, origin_x, origin_y = engine.get_map()
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
        return {
            "ok": True,
            "grid_b64": base64.b64encode(grid.tobytes()).decode("ascii"),
            "grid_shape": list(grid.shape),
            "resolution": resolution,
            "origin_x": origin_x,
            "origin_y": origin_y,
        }
    if cmd == "get_floor_area":
        try:
            area_m2, mpp = engine.get_floor_area()
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
        return {
            "ok": True,
            "floor_area_m2": float(area_m2),
            "meters_per_pixel": float(mpp),
        }
    if cmd == "find_path_odom":
        try:
            reachable, geodesic_m = engine.find_path_odom(
                float(payload.get("robot_x", 0.0)),
                float(payload.get("robot_y", 0.0)),
                float(payload.get("goal_x", 0.0)),
                float(payload.get("goal_y", 0.0)),
            )
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
        return {
            "ok": True,
            "reachable": bool(reachable),
            "geodesic_m": float(geodesic_m),
        }
    if cmd == "get_coverage_stats":
        try:
            explored_m2, gt_m2, mpp = engine.get_coverage_stats()
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
        extras = dict(getattr(engine, "_coverage_extras", {}) or {})
        payload = {
            "ok": True,
            "explored_m2": float(explored_m2),
            "gt_m2": float(gt_m2),
            "meters_per_pixel": float(mpp),
            "gt_m2_total": float(extras.get("gt_m2_total", gt_m2)),
            "gt_reachable_only": bool(extras.get("gt_reachable_only", False)),
            "spawn_island": extras.get("spawn_island"),
            "spawn_island_area_m2": extras.get("spawn_island_area_m2"),
            "spawn_island_mean_y": extras.get("spawn_island_mean_y"),
            "spawn_largest_ground_island": bool(
                extras.get("spawn_largest_ground_island", False)
            ),
        }
        return payload
    if cmd == "step":
        action = payload.get("action", "")
        count = int(payload.get("count", 1))
        try:
            collided, completed = engine.step(action, count)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        return {
            "ok": True,
            "collided": collided,
            "steps_completed": completed,
            "message": "OK",
        }
    if cmd == "reset":
        engine.reset()
        return {"ok": True, "message": "reset"}
    if cmd == "shutdown":
        global _running
        _running = False
        return {"ok": True, "message": "shutdown"}
    return {"ok": False, "error": f"unknown cmd {cmd!r}"}


def _serve_client(engine: HabitatEngine, conn: socket.socket) -> None:
    buffer = b""
    with conn:
        while _running:
            chunk = conn.recv(65536)
            if not chunk:
                break
            buffer += chunk
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                if not line.strip():
                    continue
                try:
                    payload = json.loads(line.decode("utf-8"))
                    response = _handle_request(engine, payload)
                except json.JSONDecodeError as exc:
                    response = {"ok": False, "error": f"invalid json: {exc}"}
                conn.sendall((json.dumps(response) + "\n").encode("utf-8"))
                if payload.get("cmd") == "shutdown":
                    return


def run_server(engine: HabitatEngine, socket_path: str = SOCKET_PATH) -> None:
    if os.path.exists(socket_path):
        os.unlink(socket_path)
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(socket_path)
    server.listen(5)
    server.settimeout(1.0)
    print(f"Habitat engine listening on {socket_path} (scene={SCENE})")
    try:
        while _running:
            try:
                conn, _ = server.accept()
            except socket.timeout:
                continue
            _serve_client(engine, conn)
    finally:
        server.close()
        if os.path.exists(socket_path):
            os.unlink(socket_path)


def main() -> None:
    signal.signal(signal.SIGINT, _handle_stop)
    signal.signal(signal.SIGTERM, _handle_stop)
    engine = HabitatEngine()
    try:
        run_server(engine)
    finally:
        engine.close()
        print("Habitat engine stopped.")


if __name__ == "__main__":
    main()
