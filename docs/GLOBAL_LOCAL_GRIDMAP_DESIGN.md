# Global / local grid-map split (discrete lattice nav)

**Date:** 2026-11-23 · **Branch:** `feature/global-local-gridmap` · **Flag:** `gridmap_split` (default off)

## How it works today (single map)

| Piece | Where | Behavior |
|---|---|---|
| Grid map | `explorer_bridge/known_pose_pc_mapper_node.py` + `pc_to_occupancy.integrate_depth_frame` | Privileged pose + depth → `/grid_map` (5 cm). Occupied only in the 0.05–1.0 m wall band. **Add-only:** a FREE ray never overwrites OCCUPIED, so a stale/false hit is permanent. Published with `obstacle_inflation_m` = 0.05 m (square dilation). |
| Planner | `discrete_navigator.cpp::planOnOccupancy` / `planWithFallbacks` | Lattice A* in DiscreteMove space (0.25 m steps, 10° turns), footprint `discrete_robot_radius_m` = 0.20 m on top of the 0.05 m mapper inflation, unknown traversable. One plan to the frontier, executed **open-loop** (no replanning) by `executeDiscretePlan`. |
| Frontiers | `frontier_detection` on `/grid_map`; Greedy = nearest live frontier (`exploration_brain.cpp`) | |
| Nav fail split | `explore_node::navigateNewGoalWithRecovery` + `nav_fail_policy` | After a failed nav: re-plan NEW goal and prior on the same map. Definitive no-path + clear start + prior reachable → **this frontier inaccessible** (mark dead). Otherwise → **stuck** (`stuck_events`). Empty live set while wedged → episode ends `stuck: wedged with no reachable live frontiers` (≠ success "no accessible frontier"). |
| Stuck recovery | same | Wall thrash (BACK/FWD ×growing) → zero-inflation 1 m short retreat toward the prior → alternate scan pose → (opt.) Stubborn → retry NEW once → mark dead / soft-skip. Wedge = clearance < `kWedgeClearanceM` 0.12 m on `/grid_map`. |

Failure mode we care about: one false occupied cell (glancing depth, yaw smear) near a doorway or corner stays forever, the 0.25 m effective footprint then makes the only way out "blocked", the robot looks wedged, and the episode ends early.

## Split (gridmap_split: true)

1. **Global map** = today's `/grid_map`, unchanged (add-only, prudent footprint 0.20 + 0.05 m). Frontier detection, Greedy choice and the inaccessible-vs-stuck verdict all still use it, so "this frontier inaccessible" keeps its meaning.
2. **Global planner** runs the same lattice A* on the global map but only to produce **sparse waypoints** (`latticePlanPoses` → `thinWaypoints`, every `split_waypoint_spacing_m` = 1.0 m, final = frontier goal).
3. **Local map** = `/local_grid_map` from the same mapper node (`publish_local_grid: true`): a second grid integrated with `overwrite=True` — the latest frame wins, so a free ray *can* clear an older occupied cell (cells hit in the same frame are protected). Published as an 8 m window around the robot (`local_window_m`), no mapper inflation.
4. **Local planner** = lattice A* on the local map with a small footprint (`split_local_radius_m` = 0.12 m; Habitat agent radius is 0.10 m), to the next waypoint (tol 0.30 m; final waypoint uses the normal goal tolerance). Receding horizon: execute at most `split_replan_translate_steps` = 4 forward/back steps, wait for the map, replan. Unreachable intermediate waypoints are skipped; the final one is required. Still pure DiscreteMove steps.
5. **Wedge clearance** uses the local map in split mode (current view instead of permanent stale hits).
6. **Recovery** (stuck verdict): before the old thrash/retreat, the global planner goes **optimistic**: plan on global ⊕ local overlay (local known cells win) with footprint `split_recovery_radius_m` = 0.10 m and traversed cells stamped free, toward the newest previously traversed pose with ≥ 0.35 m clearance that is 0.75–6 m away (up to 3 candidates). The local planner drives the waypoints. Inflation is "restored" simply because the next global plan uses the normal radius again. If split recovery fails, the old thrash → short retreat path runs unchanged.

Counters written to `/tmp/antistuck_summary.json` (and copied into `run_metrics.json → explore_summary`): `split_global_plans`, `split_waypoints_total/skipped`, `split_local_plans/fails`, `split_recovery_attempts/success`, alongside the existing `stuck_events`, `recovery_success`, `false_unreachable_count`.

## Files

- `ros_workspace/src/explorer_mission/{include,src}/…/gridmap_split.{hpp,cpp}` — pure helpers; `test/test_gridmap_split.cpp`.
- `explore_node.cpp` — params `gridmap_split`, `split_*`, `local_grid_topic`; `navigateSplit`, `followWaypoints`, `localDriveTo`, `splitRecovery`.
- `explorer_bridge/pc_to_occupancy.py` (`overwrite=`, `local_window`), `known_pose_pc_mapper_node.py` (`publish_local_grid`, `local_window_m`, `local_inflation_m`); `test/test_local_grid.py`.
- `launch/nav2_exploration.launch.py` — the PC mapper also reads `antistuck_params_file`.
- `experiments/profiles.py`, `experiments/antistuck.py` — new keys; nothing extra is emitted when the split is off. `experiments/configs/gridmap_split.yaml` — baseline vs split.

## Known limits / risks

- Overwrite semantics trust the latest depth frame; a single bad frame can also *erase* a real thin obstacle in the local map. DiscreteMove collision in Habitat is the backstop (move fails → replan, max 3 failures per waypoint).
- The global plan is still the conservative gate: if it fails, the frontier is classified exactly as before (no split-specific leniency), so the split mostly changes *execution* and *recovery*, not which frontiers are attempted.
- Local replanning adds a 250 ms settle per 4 steps (wall-clock cost, not step cost).
