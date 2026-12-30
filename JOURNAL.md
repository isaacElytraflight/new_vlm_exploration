# Project journal

Running log of work on **VLM-aided room exploration** (Habitat 3.0 + elytra-bridge). Written for future debugging: what broke, what fixed it, and what *didn't*.

Add a new dated section at the top when you work on this repo.

---

## 2026-12-29 — Follow-up: zero-travel timeouts stay retryable; ignore stale metrics

**Branch:** `fix/timeout-recording` (worktree `/home/elytraflight/nve_timeout_fix`, uncommitted). Spec: `~/glg_logs/timeout_fix_followup.md`.

**Why:** Review found two holes in the timeout recording fix. A timeout with zero travel or non-finite coverage/distance was being stored as `completed`, so a stalled stack would not retry. The orchestrator except-branch also merged any existing `run_metrics.json`, including a leftover file from a previous attempt of the same run dir.

**What changed:** `final_label` promotes a sub-bar timeout to `completed`/`timeout` only when coverage and distance are finite and `distance_m > 0`. Otherwise status stays `timeout`, the collector exits non-zero, and the run is recorded as error. `run_one` records `attempt_started_at` before the episode and merges `run_metrics.json` only when its mtime is from this attempt. Confirmed `_saw_odom`, `_trigger_start`, and `_start_signal_sent` exist and are set in `ExperimentCollector`.

**Verified:** experiments pytest 245 passed, 3 skipped. `python3 -m py_compile sim/scripts/experiment_collect.py` succeeded. No docker, no sim, no `.env` read.

**What did not work:** Nothing failed in the follow-up test run.

---

## 2026-12-29 — Record sub-bar 900 s timeouts as completed unsuccessful runs

**Branch:** `fix/timeout-recording` (worktree `/home/elytraflight/nve_timeout_fix`, uncommitted). Spec: `~/glg_logs/timeout_fix_spec.md`. Summary: `~/glg_logs/timeout_fix_agent_summary.md`.

**Why:** Greedy 900 s episodes on ac26ZMwG7aT finished near 0.69 coverage. The collector labeled them `status=timeout` and exited 1. The orchestrator treated any non-zero collector exit as a collection failure, overwrote `run_metrics.json` with `{status:error, error_message:...}`, and the campaign retried real unsuccessful episodes.

**What changed:** A time-limit finish under the 0.80 bar is stored as `status=completed`, `termination_reason=timeout`, `timed_out=true`. Success is still `distance_m > 0` and `final_coverage >= 0.80`. The collector exits 0 for those labeled finishes. Resume already skips `status=completed`. Coverage-stats IPC failure, rclpy shutdown, missing metrics, collector crash, and a timeout with no odom or a failed start handshake stay `status=error` and are retried. If the collector exits non-zero after writing a payload, the orchestrator keeps the metric fields and marks the run error.

**Verified:** `uv run --with pytest --with pyyaml python3 -m pytest experiments -q -p no:cacheprovider` → 239 passed, 3 skipped. No docker, no sim episode, no `.env` read. Live tree `/home/elytraflight/new_vlm_exploration` was not edited.

**What did not work:** Nothing failed in the final test run. Handshake/start failure used to become an orchestrator error only because every timeout exited 1; that path is now an explicit collector error so those runs still retry.

---

## 2026-12-27 — JR-11 spawn on largest ground island + reachable GT

**Branch:** `feature/global-local-gridmap` (working tree only, not committed). Spec: `~/glg_logs/spawn_gt_fix_spec.md`. Summary: `~/glg_logs/spawn_gt_fix_summary.md`.

**Why:** `select_ground_floor_island` spawned on the lowest island with area ≥ 5 m². On ARNzJeq3xxb, sT4fr6TAbpF, mJXqzFtmKg4, and ac26ZMwG7aT that was a small disconnected porch/pocket, so coverage sat at 0.05–0.24. Coverage GT also counted every navigable cell in the agent-height top-down slice, including other components, which capped jh4fc5c5qoQ near 0.795.

**What changed:** Default spawn is now `select_largest_ground_island`: y0 is the lowest large-island mean Y, candidates are large islands within `HABITAT_GROUND_ISLAND_BAND_M` (default 1.0 m) of y0, and the largest area wins. Toggle `HABITAT_SPAWN_LARGEST_GROUND_ISLAND` (default on); off restores the old lowest-island choice. Coverage denominator is the 4-connected navigable component of the recorded spawn cell (`HABITAT_GT_REACHABLE_ONLY`, default on). The numerator is revealed cells inside that component. `get_floor_area` uses the same reachable mask plus wall dilation. `run_metrics.json` keeps the old fields and adds `gt_m2_total`, `final_coverage_total`, `gt_reachable_only`, `spawn_island`, `spawn_island_area_m2`, `spawn_island_mean_y`, and `spawn_largest_ground_island`. When the reachable toggle is on, `gt_m2` is the reachable denominator. Coverage samples used for the success bar and plateau stop come from `get_coverage_stats`, so they use that same denominator. Orchestrator passthrough includes the four Habitat env vars.

**Verified:** colcon 235 tests, 0 failures. Container pytest `test_py` 224 passed. Host experiments 197 passed, 3 skipped. Sim script unit tests passed. Offline 14-scene check: four of the five previously bad scenes now spawn on the expected large island; previously good scenes, including multi-level 2azQ1b91cZZ and ULsKaCPVFJR, kept the old island. Vvot9Ly1tCj still selects island 13 (5.68 m², y −1.157) because island 1 (381.56 m², y 0.043) is 1.20 m above y0, outside the 1.0 m band. No sim episode, no live VLM call. `~/.config/gemini.env` and `sim/.env` were not read.

**What did not work:** The specified 1.0 m band does not lift Vvot9Ly1tCj onto island 1. A 1.25 m band would. Band default was left at 1.0 m as specified.

---

## 2026-12-27 — JR-11 Wave 1 review fixes

**Branch:** `feature/global-local-gridmap` (working tree only, not committed). Spec: `~/glg_logs/wave1_fix_spec.md`. Summary: `~/glg_logs/wave1_fix_summary.md`.

**Why:** Review found four Wave 1 defects: OpenAI-compat treated Ollama `num_predict=24` as `max_tokens`; Gemini Decision labeled the first image as the map even when `VLM_CHOICE_INCLUDE_MAP=0`; `n_images_sent` counted history images only on the `query_chat` path; HTTP 200 bodies with an `error` object were treated as empty answers.

**What changed:** `openai_compat` ignores `num_predict` and sends `max_tokens` only when `VLM_OPENAI_MAX_TOKENS` is set. A 200 response with `error` is a failure; retry only for 408/429/5xx, with the key scrubbed. Gemini Decision labels camera views as Images 1..n when the map is absent, and criteria no longer claim a map. `n_images_sent` is current-request images on both the `query_chat` and legacy `query()` paths.

**Verified:** colcon build of explorer_msgs, explorer_bridge, explorer_mission succeeded. colcon test-result 235 tests, 0 failures. Container pytest `test_py` 224 passed (`test_media_stitch.py` ignored). Host experiments tests 194 passed, 3 skipped (`uv run --with pytest --with pyyaml`). No sim episode, no live VLM call. `~/.config/gemini.env` and `sim/.env` were not read.

**What did not work:** Nothing failed in the final test runs.

---

## 2026-12-27 — JR-11 Wave 1 brain comparison wiring

**Branch:** `feature/global-local-gridmap` (working tree only, not committed). Spec: `~/glg_logs/wave1_spec.md`. Summary: `~/glg_logs/wave1_agent_summary.md`.

**Why:** Wave 1 of the ICRA comparison needs a seeded random-frontier baseline on the same candidate set as `vlm_frontier_choice_norad`, VLM ablation toggles, an OpenAI-compatible backend, and a dry-runnable matrix YAML.

**What changed:** `random_frontier` reuses `VlmFrontierChoiceBrain` with `no_radius=true` and a random-pick mode. It does not call the VLM (`wantsVlmScores()` is false). The RNG is `std::mt19937_64` seeded from `HABITAT_SPAWN_SEED`, else `/data/spawn_seed.txt`, else 0, and is reset on episode start. Decision detail looks like `random frontier pick k/n (seed S)` and the existing VLM choice event still carries candidate ids. `VLM_CHOICE_HISTORY_TURNS=0` now means no history is stored or sent. `VLM_CHOICE_INCLUDE_MAP` and `VLM_CHOICE_INCLUDE_VIEWS` (default 1) drop the map or the camera views and rewrite the prompt; both off falls back to the map. Choice JSONL records now include `history_turns_cfg`, `history_msgs_sent`, `include_map`, `include_views`, and `n_images_sent`. `choice_blacklist_radius_m` (and optional `choice_max_frontiers`) are ROS params and YAML keys; params yaml emits them only when a cell sets them. New backend `openai_compat` (aliases `openrouter`, `openai`) talks to `{VLM_OPENAI_BASE_URL}/chat/completions`. Env names: `VLM_OPENAI_BASE_URL`, `VLM_OPENAI_MODEL`, `VLM_OPENAI_API_KEY_ENV` (default name `OPENROUTER_API_KEY`), `VLM_OPENAI_TIMEOUT_S`, `VLM_OPENAI_MAX_TRIES`, `VLM_OPENAI_BACKOFF_S`, `VLM_OPENAI_MAX_TOKENS`, `VLM_OPENAI_TEMPERATURE`. The orchestrator forwards the named key with `docker exec -e <NAME>` only. Matrix: `experiments/configs/wave1_icra.yaml`.

**Verified:** colcon build of explorer_msgs, explorer_bridge, explorer_mission succeeded. colcon test-result 235 tests, 0 failures (baseline 226). Container pytest `test_py` 215 passed (`test_media_stitch.py` ignored). Host experiments tests 194 passed, 3 skipped. `wave1_icra.yaml --dry-run` expanded 11 cells × 7 scenes × 20 seeds = 1540 runs. No sim episode, no live VLM call. `~/.config/gemini.env` and `sim/.env` were not read.

**What did not work:** Host `python3 -m pytest` is not installed on this machine (`No module named pytest`); the same suite was run with `uv run --with pytest --with pyyaml python3 -m pytest experiments`. The sim container was not recreated, so compose defaults for the new env vars apply only after the next recreate; per-episode `.env` passthrough is the live path.

---

## 2026-12-02 — JR-9 follow-up: plateau anchor and label

**Branch:** `feature/global-local-gridmap` (committed, not pushed).

**Why:** The plateau window reset only when a sample beat the running best by more than `plateau_eps`. A creep of +0.001 per sample never reset it, and the stop clock could elapse during that climb or at the instant coverage crossed the bar after a long flat spell. A plateau stop also forced `termination_reason=success` even when final coverage was under the bar.

**What changed:** The window anchor is the coverage at the start of the current window. Cumulative gain above `plateau_eps` resets it. `should_stop` is `now - max(last_material_t, coverage_bar_reached_t_s) >= plateau_stop_s`. The collector passes the raw status (`completed`, unless coverage stats already failed) and node reason `coverage_plateau_stop` into `final_label` and stores that pair. `stop_cause` stays `coverage_plateau`. A sub-bar plateau is not relabeled success.

**Verified:** colcon test-result 226 tests, 0 failures (gtest XML 215 cases, 0 failures). Container pytest `test_py` 194 passed (`test_media_stitch.py` ignored). Host `pytest experiments` 181 passed, 3 skipped. No sim episode, no VLM call. `~/.config/gemini.env` was not read.

**What did not work:** Nothing failed in the test runs.

---

## 2026-12-02 — JR-9 coverage success label and plateau stop

**Branch:** `feature/global-local-gridmap` (committed, not pushed). Spec: `~/glg_logs/labels_spec.md`. Summary: `~/glg_logs/labels_agent_summary.md`.

**Why:** All 18 greedy runs in `ablation_run_fixcheck_greedy` finished at final_coverage 0.9007, but 7 were labeled `exhausted_after_failures` and 2 `stuck`. `classifyCompletion` returns exhausted whenever a frontier was killed, and the wedge guard returns stuck. Seed 4 was already on the ceiling around 175 s and then thrashed until 590 s.

**What changed:** The collector stores the node text in `node_termination_reason` and sets `termination_reason` to `success` when `final_coverage >= success_coverage` (default 0.80) and `distance_m > 0`. That applies to a completed run and to a timeout; a timeout that clears the bar is stored as status `completed` with `timed_out: true`. Under the bar, the node reason is kept. `error` and `interrupted` are left alone. The antistuck CSV uses that final label and appends `node_termination_reason`. After the bar, if coverage does not rise by more than `plateau_eps` (default 0.002) for `plateau_stop_s` seconds (default 120; 0 disables), the collector ends the episode: status `completed`, `termination_reason` `success`, `stop_cause` `coverage_plateau`. `coverage_bar_reached_t_s` and `coverage_peak_t_s` are recorded on every run. The orchestrator already tears the episode down when the collector returns (metrics file, sidecars, `stop_sim.sh`). It now forwards `--success-coverage`, `--plateau-stop-s`, and `--plateau-eps` from optional yaml fields of the same names. `classifyCompletion` is unchanged, so the explore log still prints the raw reason.

**Verified:** colcon test-result 226 tests, 0 failures (gtest XML 215 cases; the extra 11 are ctest executables). Container pytest `test_py` 194 passed (`test_media_stitch.py` ignored). Host `pytest experiments` 172 passed, 3 skipped. Read-only relabel of the 18 greedy `run_metrics.json` files: all 18 would be `success`. No sim episode, no VLM call. `~/.config/gemini.env` was not read.

**What did not work:** Nothing failed in the test runs. The node log is still the raw reason on purpose; the coverage label lives in `run_metrics.json`.

---

## 2026-12-01 — JR-8 early stops and recorder lag

**Branch:** `feature/global-local-gridmap` (committed, not pushed). Spec: `~/glg_logs/fixes_spec.md`. Summary: `~/glg_logs/fixes_agent_summary.md`.

**Why:** About 5% of launches completed at 0 steps because rotate_360 aborted on an unconnected TF tree and the brain then saw an empty grid. Mid-run, a robot at 0.14–0.26 m clearance was marked inaccessible by the 0.20 m lattice while the optimistic chain was never consulted, and norad stopped after five such verdicts. The collector started 9–142 s after explore, so its odom integral missed the opening drive. Every norad profile apply failed with "Unknown profile".

**What changed:** Startup waits for two consecutive map→base_link lookups and up to 5 s for the rotate_360 starting yaw, retries the initial scan, waits ≤3 s for a post-scan `/grid_map`, and ends a still-empty zero-step episode as `degenerate_start`. Experiments set `EXPLORER_WAIT_FOR_START=true` (`start_handshake`, default true) so explore blocks on `/exploration/start` until the collector has reset coverage meters. `brain:*` profiles apply. Inaccessible checks use the same optimistic global chain as split navigation, a footprint-sized start threshold in split mode, and treat a second same-pose inaccessible verdict as stuck. Completions after kills re-detect (bounded) and are labeled `exhausted_after_failures`. The wedge guard still says `stuck`.

**Verified:** gtest XML 215 cases, 0 failures (colcon test-result prints 226 because it also counts the 11 ctest executables). Container pytest `test_py` 194 passed (`test_media_stitch.py` ignored). Host `pytest experiments` 144 passed, 3 skipped. No sim episode, no VLM call. `~/.config/gemini.env` was not read.

**What did not work:** `ament_target_dependencies(std_srvs)` failed until `find_package(std_srvs)` was added. The profile test first looked for a closing quote immediately after the word "profile"; the script's message is `Unknown profile: $PROFILE`.

---

## 2026-12-01 — Choice-brain timelapse marks the pick, not "1 1 5"

**Branch:** `feature/global-local-gridmap` (left uncommitted).

**Why:** `vlm_frontier_choice` / `_norad` / `_global` store the pick as openness 5 and every other candidate as 1. `overlay_map` printed those digits, so the nav-plan timelapse read "1 1 1 1 5".

**What changed (display only):** Brains whose id contains `frontier_choice`, plus the `aitha_vlm` alias, draw no numeric labels. The pending pick (score 5, not visited, not fully explored) gets a hot-pink star on the existing dot (BGR `255,0,200`). The orange current-node ring stays. `vlm_choice_dijkstra`, the openness-rating brains, and a missing/unknown id still print 0–5. Brain id is `MAP_OVERLAY_BRAIN_ID` if set, otherwise `/data/selected_brain.id` (mtime-cached, one read per frame). `openness_label_text`, scores, navigation, `vlm_node.py`, and the VLM prompt map (1..N badges) are unchanged.

**Verified:** container `pytest test_py` — 192 passed, `test_media_stitch.py` ignored. No sim run. The key file was not read.

---

## 2026-12-01 — Gemini Decision 1 backend `VLM_BACKEND=gemini_decision`

**Branch:** `feature/global-local-gridmap` (left uncommitted).

**What changed:** `GeminiDecisionBackend` calls the Decisions API (`gemini-decision-1`). Decision 1 is a calibrated classifier: one forward pass, no reasoning text, no thinking tokens. The frontier-choice prompt, images, and history are unchanged; the reply is the winning frontier number. Option ids are zero-padded `f01`..`fNN` so ties keep numeric order. One candidate skips the API. Retries use a wall-clock budget (`VLM_GEMINI_DECISION_MAX_RETRY_S`, default 300s) with backoff capped at 30s; the SDK retry is `attempts=1`. Choice logs gain `probabilities` and `confidence` only when the backend exposes `last_decision`. `BRAIN_BACKEND=gemini_decision` on `~/glg_logs/run_until50_gemini.sh` selects this path; the default `gemini` driver is unchanged. Free tier is 200 RPM and 10,000 RPD. No live API call and no sim run in this change. The key file was not read.

---

## 2026-12-01 — Gemini 4 Hydrogen backend for `vlm_frontier_choice_norad`

**Branch:** `feature/global-local-gridmap` (left uncommitted).

**What changed:** `VLM_BACKEND=gemini` now uses the `google-genai` SDK (`GeminiGenaiBackend`, model default `gemini-4-hydrogen`, thinking level `LOW`). Prompt, images, history, and `parse_choice` stay on the qwen path. The SDK's own 5-attempt HTTP retry is turned off (`HttpRetryOptions(attempts=1)`) so the backend's 4-try backoff is the only retry. `GEMINI_API_KEY` is forwarded with `docker exec -e GEMINI_API_KEY` (name only) and is not written into the per-run `.env`. When that forward is active, the episode start recreates the tmux server so the new session inherits the variable. Driver: `~/glg_logs/run_until50_gemini.sh` plus `until50_gemini_status.py`. The key file was not read. The until-50 batch and the sanity run were not started.

**Verified:** mission pytest 142 passed in the container; experiments pytest 133 passed, 2 skipped. `colcon build --symlink-install` linked `gemini_genai.py`. A fake key (`FAKE_TEST`) showed up by name in the `vlm_node` process environment after the tmux restart, and the value matched the fake key without being printed. `get_backend().validate()` succeeded with that fake key and made no API call.

---

## 2026-11-23 — Split + optimistic global retry is canon

50 seeds on `JmbYfDe2QKZ` (greedy_nearest): 40/48 non-degenerate runs reached ~90%, 8 real failures (3 wedges, 5 false frontier kills). Good enough to move on; `gridmap_split` + `split_optimistic_global` are now the defaults everywhere (profiles, `/explore`, mapper local grid). Legacy modes via `gridmap_split: false` / `split_optimistic_global: false`. Next: compare brains (Aarush thesis protocol, local Ollama VLM).

---

## 2026-11-02 — Anti-stuck replacement behind ablation flags

**Branch:** `feature/revisit-antistuck`

**Why:** Greedy runs were ending early on frontiers the lattice called unreachable, and on corner traps. The nav-fail split stays: ComputePath 204/206/208 with a clear start is `kInaccessible`; everything else is `kStuck`.

**What changed (all default off, so a flag-free launch matches the previous greedy run):**
- Timed blacklist: re-admit after 150 planner steps or a 1 m map change, then permanent after 3 re-admissions. Every transition is logged with id, pose, and reason.
- Optimistic lattice retry at 0.10 m inflation after the conservative footprint fails. Cells the robot has occupied are stamped free on that grid.
- Goal relaxation: force-free a robot-radius patch at start and goal, then accept 0.25 / 0.50 / 0.75 m. Unknown cells stay traversable, with an optional step-cost penalty (default 1.0 does not change today's costs).
- Greedy score `path_distance - w * clearance`. `w = 0` is still Euclidean nearest. Clearance below `greedy_min_clearance_m` is skipped.
- After the 1 m retreat fails, Stubborn recovery alternates ±30/60/90° turns with a forward step, up to 10 tries. Ten consecutive failed forwards start that recovery.
- An empty live set does not end the episode while a blacklist entry can still return. `step_budget` (0 = off) stops at a fixed action count and records coverage.
- `gt_navmesh_check` asks Habitat `find_path` on each inaccessible verdict. The collector writes `antistuck_summary.csv`.

**Tests:** `test_discrete_navigator` is 16/16 after the doorway fixture was narrowed to a 5-cell gap (0.22 m inflate fails, 0.10 m passes) and the stamp-free case clears a full wall the lattice actually cannot cross. `test_antistuck`, `test_exploration_brain`, and `test_nav_fail_policy` were already green.

**Elytra:** Start Ablation Batch now reads `experiments/configs/greedy_antistuck_ui.yaml` (the six greedy cells, `JmbYfDe2QKZ` only). The open UI re-reads that path from `project.yaml` on each status poll. `smoke.yaml` is unchanged.

**Blacklist wait loop:** re-admission ran only when a new frontier pose matched a blacklist entry. `greedy_blacklist` seed 1 detected frontiers, rejected them, and spun on 4 unmatched pending entries (planner step past 2900, 200 ms per lap). `tickBlacklist` now ages every entry from the map hash at its stored pose, so the step window still expires when that pose is absent and the episode can end.

**Not done this session:** the 6×3×20 matrix was not launched. Only `JmbYfDe2QKZ` is on disk (`17DRP5sb8fy` and `1LXtFkjw3qL` are not), and the sim container was down.

---

## 2026-10-06 — False stuck: thrash and 1 m retreat in place

**Evidence (`ablation_run_20261006_215214`, greedy, clearance 0.164–0.185 m):** Lattice retreat of 0.99 m toward the same prior succeeded, then the NEW frontier still had no path. Next cycle wall-thrash walked ~1 m back out and the retreat walked back. Phase text said short retreat. Episode ended `stuck: wedged with no reachable live frontiers`. The cell was free and the retreat plan executed.

**Cause:** `unstick_min_clearance_m` default 0.25 m. Anything under that plus `NO_VALID_PATH` is stuck recovery (thrash + retreat), even when the robot can still path to the prior. Real death poses were ~0.05–0.10 m.

**Fix:** Wedge cutoff `kWedgeClearanceM` = 0.12 m. At 0.16 m a definitive no-path is inaccessible (mark the frontier, no shuffle). 0.09 m stays stuck so a wedged start is not mass-blacklisted.

---

## 2026-10-06 — Spawn yaw crashed habitat set_state

**Symptom:** `habitat_engine.py` died in `apply_ground_floor_constraints` at `agent.set_state`: `quat_from_coeffs` did `coeffs[3]` on a Magnum quaternion (`TypeError: '_magnum.Quaternion' object is not subscriptable`).

**Fix:** Pass yaw as habitat's `(x, y, z, w)` float vector (`yaw_to_habitat_quat_coeffs`). Restart the episode; the script is bind-mounted.

---

## 2026-10-06 — Paper completion metric + seed-varying spawns

**Why:** Tonight's greedy runs need to be comparable to Aarush's thesis (Ch. 4), and seed 0 / seed 1 were still starting in the same place.

**Completion metric.** Thesis Table 4.3 records exploration percentage from a privileged reveal: 5 m radius, 90° FOV around the ground-truth pose, traversable cells only (white untraversable area is outside the percentage), plotted against distance. We were recording free+occupied over floor+walls, and `fov_deg` was stored but never applied (always a full disc). `get_coverage_stats` now accumulates that privileged mask separately from `/grid_map`. Configs `smoke.yaml` and `greedy_stress.yaml` set `fov_deg: 90`, `reveal_radius_m: 5.0`. The old 89.2% "full" bar was that previous ratio on `JmbYfDe2QKZ`, not the paper's success line.

**Spawns.** `select_spawn_with_clearance` kept the first sample with ≥ 0.4 m clearance. If `pathfinder.seed` never reached the engine (env dropped across the conda subshell), every fresh process drew the same cloud and the same first point. Fix: orchestrator writes `/data/spawn_seed.txt` (and eval fov/radius files); `start_sim.sh` exports them before the engine starts; the pose is `random.Random(seed)` over the clearance-qualified cloud, plus a seed yaw. World pose is `/tmp/habitat_spawn.json` and `run_metrics.json` `spawn_habitat`. Odom still starts at (0, 0) — that is the episode origin, not the Habitat spawn.

---

## 2026-09-30 — Milestone: discrete nav traverses the room

**Evidence (`ablation_run_20260930_140918`, scene `JmbYfDe2QKZ`, `greedy_nearest`, reveal 5 m):**

| Seed | Result | Mapped | Path | Time | Unstick / backtrack | Recovered |
|------|--------|--------|------|------|---------------------|-----------|
| 0 | `termination_reason=stuck` — wedged, no reachable live frontiers | 75.0 / 84.1 m² (89.2%) | 88.1 m | 151 s | 5 / 5 | 2 |
| 1 | `termination_reason=success` — no live frontiers | 75.0 / 84.1 m² (89.2%) | 65.9 m | 109 s | 2 / 3 | 2 |

Both seeds reached the same mapped area this scene has hit on earlier real successes. Short retreats (~1 m, not a return across the room) ran and some recoveries completed. Seed 0 still ends `stuck` because the final pose was wedged after the map was exhausted; the coverage matches seed 1’s clean finish.

**Also fixed before that campaign could start:** `ablation_run_20260930_140134` created empty run dirs. `start_sim.sh` was CRLF, so bash died on `set -eo pipefail` and the tmux session vanished (`new_session_rc=0 has_session_rc=1`). `.gitattributes` keeps `*.sh` as LF.

---

## 2026-09-30 — Short stuck-recovery retreat (~1 m)

**Symptom:** After a NEW-frontier nav failure classified as stuck, the backtracking stage navigated all the way to the previous scan pose (often 5+ m across the room). That full return was a debugging sanctuary, not something the discrete lattice planner still needs.

**Change:** After wall thrash, retreat at most `stuck_retreat_m` (default 1.0 m) toward the previous frontier. If that pose is already closer than the budget, go there. Arrival tolerance for the hop is `min(discrete_goal_tol_m, 0.40)` so the 1 m goal-accept radius does not treat the retreat as already done. DFS parent hops stay theoretical (no motion). If the short hop fails, the existing alternate-scan-pose fallback is unchanged.

**Not changed:** Theoretical DFS backtrack still adopts the parent in place.

---

## 2026-09-30 — Ablation batch created empty runs

**Evidence (`ablation_run_20260930_140134`):** Both seeds `status=error` in ~15s, no logs/media. `failed to start episode tmux session after retries: new_session_rc=0 has_session_rc=1`.

**Root cause:** `sim/scripts/start_sim.sh` was CRLF in the Windows worktree (`core.autocrlf=true`). The container bind-mounts that file. Bash exits on line 4: `set: pipefail\r: invalid option name`, so the tmux session disappears before `has-session`.

**Fix:** Convert `start_sim.sh` to LF. `.gitattributes` sets `*.sh text eol=lf` so checkout does not put CR back.

---

## 2026-09-21 — Discrete lattice navigation (stop quantizing Nav2)

**Branch:** `discrete-lattice-nav`

**Why:** Hexapod moves in DiscreteMove steps. Nav2→cmd_vel→quantize was the root wedge source; stuck protocols were compensating.

**Change:**
- Lattice A* in DiscreteMove action space on `/grid_map` (`planOnOccupancy`): F/B 0.25 m, turn ±10°, soft footprint inflation, unknown traversable.
- Default `navigation_mode:=discrete`; Nav2 + `cmd_vel_to_discrete` only if `navigation_mode:=nav2`.
- Frontiers default `/grid_map`. Path-exists checks use the same lattice planner.
- Straight-line `planToPose` kept as obstacle-unaware helper only.

**Run:** rebuild `explorer_mission`, restart episode (start_sim already passes discrete). Opt back into Nav2 with `navigation_mode:=nav2`.

---

## 2026-09-21 — Soft-skip wedged goals (no 31 min keep-live loop)

**Evidence (`ablation_run_20260921_215537` seed1):** Seed0 hit **89.2%** real success. Seed1 cancelled after ~35 min: **317× `wedged_keep_live`** on goal **101** at `(-3.73,-8.55)`, clearance 0.048, 11 live frontiers unused.

**Root cause:** keep-live left the same nearest goal in `live_`; recovery retried forever.

**Fix:**
1. Greedy `onNavFailed(mark_dead=false)` still `eraseLive` (soft-skip, not geographic dead).
2. Resolutions `wedged_soft_skip` / `recovery_failed_soft_skip`.
3. `shouldAcceptBrainComplete(false)` → terminate `stuck` instead of fake success when soft-skips empty live while wedged.
4. Policy helpers `shouldSoftSkipWedgedGoal` / `shouldAcceptBrainComplete` (`kMaxWedgedKeepLivePerGoal=1`).

---

**Evidence (`ablation_run_20260920_172413`):** Both seeds `term=success` / `no live frontiers` at 67.7% / 83.8%. Not real completion.

**Sequence (both seeds):** Robot ends at a death pose with `start_clearance_ok=false` (`clearance≈0.05–0.10`, `costmap_at_robot=99`). Then a burst of **instant (~30ms) Nav2 208** fails — one per remaining live frontier — each classified `inaccessible` → `mark_dead`. Live hits 0 → brain `complete`. Seed0: 19 mark_deads in ~1s at `(-1.22,-1.84)`. Seed1: one real stuck recovery (`wedged_retry_mark_dead`) then 15 instant inaccessible mark_deads at `(-1.72,-3.37)`.

**Root cause:** Prior policy treated non-substantive definitive reject as inaccessible *even when start was wedged* (to avoid thrash→terminate). Planner cannot leave a wedged start, so **every** goal looks like 208 → mass blacklist → fake success.

**Fix:**
1. `classifyNewGoalNavFailure`: inaccessible **only** when `start_clearance_ok` (instant 208 while wedged → stuck / recover).
2. `shouldMarkDeadAfterStuckRecovery`: return `start_clearance_ok_after` (still-wedged → `wedged_keep_live` / `recovery_failed_keep_live`, keep frontier).
3. Wire those resolutions in `explore_node` post-recovery returns.

**Did not work previously:** never-terminate + always mark-dead after recovery stopped `terminate_stuck` but created this false-success wipe.

---

## 2026-09-20 — Seed0: never terminate from nav recovery

**Seed0 (`161218`):** Substantive 106 fail mid-path to far goal; thrash landed ~1m from prior → `nearPose` counted return OK → NEW retry failed while wedged → `terminate_stuck` at 53% with 17 live frontiers.

**Fix:**
1. `nearPose` only counts as successful return if clearance is OK.
2. Recovery never returns `terminate_stuck` — always mark NEW dead and continue (`recovery_failed_mark_dead` / `wedged_retry_mark_dead`).
3. `shouldTerminateAfterReturnToPriorFailed` always false.

---

## 2026-09-20 — Still-wedged post-recovery: mark dead, don't terminate

**Evidence (`ablation_run_20260920_161218`):** Seed1 reached **89.2%** then `terminate_stuck` after return/sanctuary + NEW retry with clearance still ~0.1m (12 live frontiers left). Instant-reject + sanctuary fixes were working (`recovery_failed_mark_dead`, inaccessible mark_dead).

**Fix:** `shouldMarkDeadAfterStuckRecovery` always returns true → publish `wedged_retry_mark_dead` / `retry_failed_mark_dead` and continue. Geographic dead-pose radius limits resurrection.

---

## 2026-09-20 — Return-to-prior terminate: skip thrash on instant 208

**Evidence (`ablation_run_20260920_154400`):** Geographic dead fix OK (no corner resurrection). Both seeds still `terminate_stuck` after thrash on **non-substantive** (~30ms) Nav2 208 fails.

**Fix:**
1. `classifyNewGoalNavFailure(..., substantive)`: instant definitive reject + prior OK → **inaccessible** (mark dead, no thrash) even if clearance low.
2. If thrash still runs and return-to-prior fails: try other `scan_poses_` sanctuaries; if those fail but alternates existed → `recovery_failed_mark_dead` and continue (terminate only when no alternate sanctuary exists).

**Verify:** `test_nav_fail_policy` + brain tests green after rebuild.

---

## 2026-09-20 — Greedy death-corner: id-only dead_ resurrects same pose

**Evidence (`ablation_run_20260915_200851`):** Both seeds terminate `stuck: cannot return to previous node`. Nav_fail shows universal Nav2 **208**; death corner **(-0.55,-3.45)** reappears as new ids (28→34→35→36) after `mark_dead`.

**Root cause A (fixed for all brains):** Frontier id churn + id-only `dead_` → geographic blacklist never sticks. Applied `dead_pose_radius_m` (default 1.0) in greedy, tree DFS, frontier graph, and choice+dijkstra.

**Fix verify:** `test_exploration_brain` 40 passed (incl. tree/graph same-pose resurrection tests).

**Root cause B (open):** Return-to-prior after thrash. Separate; do not guess thrash changes yet.

---

## 2026-09-15 — Stuck investigation: log-only instrumentation (no behavior change)

**Goal:** Capture nav-fail evidence in ablation `events.jsonl` before guessing more recovery heuristics.

**Added:**
- `explorer_msgs/NavFailEvent` on `/exploration/nav_fail` (`classified` + `resolved`) with Nav2 codes, clearance, `/grid_map` + `/global_costmap/costmap` cell samples
- `BrainDecisionEvent`: `robot_x/y`, `goal_distance_m`
- Event logger + `event_shapes` compact helpers
- Frontier inset mean/moved ROS_INFO in detect

**Verify:** host `test_event_log_shape` 14 passed; in-container `test_frontier_detection` + `test_nav_fail_policy` passed; `colcon build explorer_msgs explorer_mission` OK.

**Next:** run `greedy_stress.yaml` on `JmbYfDe2QKZ` and analyze `exploration/nav_fail` trails.

---

## 2026-09-15 — Checkpoint commit (serious nav issues remain)

Shipped working-tree nav-fail / path-follow / ablation-ops fixes to `main`. **Not claiming solved:** DiscreteMove corner follow still imperfect; advanced recovery ending `stuck` often underperforms older thrash-forever coverage; fake early `success` / mass-blacklist remains a metric hazard. Documented in `FUTURE_GOALS.md` and `design_doc.md`.

---

## 2026-09-09 — DiscreteMove path follow (corners), not recovery

**Symptom:** Nav2 blue `/plan` arcs around corners; Habitat still “sharp left into wall.” Recovery/blacklist looked crazy but was downstream.

**Root cause:** `cmd_vel_to_intent` with `turn_over_drive_ratio=1.0` chose **FORWARD** on mild RPP arcs (`|ang|/|lin|` ~0.5–0.9). A 0.25 m straight step with residual yaw hits the wall.

**Fix (bridge only):**
1. Default `turn_over_drive_ratio` **1.0 → 0.5**
2. New `drive_max_angular=0.12`: if `|angular_z| >=` gate while driving → **TURN** (Habitat only walks when roughly aligned)
3. Keep turn-flip hysteresis unchanged

**Verify:** `pytest` `test_cmd_vel_to_discrete.py` 17 passed. Live node params `0.5` / `0.12`. Short greedy smoke `path_follow_smoke.yaml` → `ablation_run_20260909_021612` completed (~22 m / 53 % cov / still `termination_reason=stuck` — recovery revisit separate).

**Not in this pass:** thrash/blacklist/inflation heuristics.

---

## 2026-09-09 — Ablation 013854: apply Node not found + wedged thrash-burn

**seed0:** `error` — `apply_exploration_profile failed: Node not found`. Soft-fail required `ros2 param describe /explore` success; DDS blip → hard abort despite brain already at launch.

**seed1:** “completed” ~144 s / 63 % cov but only 3 visited; from ~08:42 every goal → unstick+backtrack (~6 s) then mark dead until empty. Wedged start → stuck path → still marked dead after recovery.

**Fix:** Always soft-fail apply when brain set at launch. After stuck recovery, if start still low-clearance → `termination_reason=stuck` (no further blacklist); mark dead only if start is clear.

---

## 2026-09-09 — Wall ram → confuse → early give-up / mass blacklist

**Pattern:** Drive into wall → DiscreteMove kept succeeding with `collided=True` → start wedged → every NEW goal `NO_VALID_PATH` while prior “OK” via nearPose → inaccessible mass-blacklist; or thrash/abandon. Soft-fail to score 0 also killed frontiers. Goals sat on free↔unknown edge.

**Fixes**
1. Bridge: abort DiscreteMove on Habitat `collided` (even if step success).
2. Inaccessible requires **start clearance OK**; wedged start → stuck recovery, not blacklist-all.
3. Soft-fail missing VLM views → score **1** (not 0).
4. Inset frontier goals **0.35 m** into known free before Nav2.

**Tests:** bridge collide abort; nav_fail start clearance; frontier inset.

---

## 2026-09-09 — Senseless thrash on every frontier

**Symptoms:** Robot thrashing back/forth repeatedly; logs show Wall unstick 1–5 for each NEW goal while planner fails `from (-2.73, 3.30) to <many goals>` with NO_VALID_PATH in ~30 ms.

**Root cause:** `nav_attempt_substantive` gate forced near-instant definitive fails into **stuck** (thrash) instead of **inaccessible**. Thrash is for a stuck robot, not for “this frontier has no plan while prior is fine.” Step scale ×3 made it worse.

**Fix:** Inaccessible again = prior OK + definitive NEW unplannable (no substantive-nav requirement). Thrash scale back to ×1.

---

## 2026-09-09 — Nav2 “good path” but NO_VALID_PATH (inflation &lt; robot)

**Symptoms:** NavigateToPose aborts in ~30 ms with `nav_error_code=208`. Planner: `GridBased failed to plan from (1.95, 3.30) to …: Failed to create plan with tolerance of: 1.0` for **many different goals from the same start**. Costmap warns: inflation 0.15 &lt; inscribed ~0.186 (`robot_radius` 0.18).

**Root cause:** Not controller / “invisible wall” in the occupancy view. NavFn cannot leave a start that is lethal/inflated relative to `robot_radius`. Occupancy free corridors look open on the map render, but the costmap footprint+inflation made starts (esp. after thrash near walls) unplannable. Config had intentionally tight inflation 0.15 after 0.30 blocked corridors, but left `robot_radius` at 0.18.

**Fix:** `inflation_radius` 0.15 → **0.22** (global+local); explore restore default matches. Tests: inflation ≥ robot_radius; reject 0.15-with-0.18 regression. **Needs episode restart** to reload Nav2 YAML.

---

## 2026-09-09 — Thrash skipped / invisible on near-instant Nav2 abort

**Symptoms:** User: robot not doing back-and-forth recovery. Campaign `010114`: one short `backtracking` then same-second flood of navigates → complete. Logs showed Wall unstick 1–5 in ~0.5s (1–3 DiscreteMove steps), then later frontiers marked without thrash.

**Root cause:** Near-instant Navigate ABORT + ComputePath `NO_VALID_PATH` still counted as inaccessible (no thrash). Thrash step counts were too small to see.

**Fix:** Inaccessible also requires substantive nav attempt (≥1.5s). Near-instant abort → stuck → thrash. Thrash steps ×3 (3/3/6/6/9). Publish phase `unsticking` during thrash.

**Tests:** `test_nav_fail_policy`, `test_wall_unstick` updated.

---

## 2026-09-09 — Inaccessible only on definitive ComputePath codes

**Symptoms:** After requiring NEW-goal plan fail, `ablation_run_20260909_004651` still mass-marked frontiers dead in &lt;1s. Logs: `NavigateToPose failed with code 6` (ABORTED) then `NEW frontier has no theoretical path and prior N reachable — mark inaccessible`.

**Root cause:** ComputePath was returning failure without a trusted unreachable code (or code 0 / TF / timeout). Classifier treated any `!new_goal_plan_ok` as inaccessible while prior was reachable → same flood.

**Fix:** `isDefinitiveGoalUnreachable` only for Nav2 codes GOAL_OUTSIDE_MAP(204), GOAL_OCCUPIED(206), NO_VALID_PATH(208). Inaccessible requires that flag. Otherwise stuck recovery. Explore logs `nav_code` / `new_plan_code` / `definitive` on every NEW fail.

**Tests:** `test_nav_fail_policy` green after rebuild.

---

## 2026-09-09 — Inaccessible needs failed NEW plan (+ zombie init)

**Symptoms:** Ablation `ablation_run_20260909_002650` finished `failed=0` but episodes ended in seconds (~52–55% coverage, &lt;1 m travel on seed1) with `no live frontiers` / `termination_reason=success`. Events showed dozens of NEW goals marked dead in one second while `visited_ids` stayed `[12,4]`.

**Root cause:** `classifyNewGoalNavFailure` treated “prior still plannable” as inaccessible. After a fast NavigateToPose fail the robot is still at the prior scan pose, so `theoreticalPlanTo(prior)` is always true → every frontier burned dead. Also: container PID 1 was `tail -f /dev/null` (no reaper) → defunct `explore_node` + leftover ablation collectors.

**Fix**
1. Classifier now requires `prior_ok && !new_goal_plan_ok` for inaccessible; if NEW still has a theoretical path → stuck recovery instead.
2. `explore_node` calls `theoreticalPlanTo(goal_pos)` before classifying.
3. `docker-compose.yml`: `init: true` so tini reaps orphans; cleanup_episode also kills experiment collectors.

**Tests:** `test_nav_fail_policy` (8) green after rebuild.

**Note:** Existing zombie clears only on container recreate (`compose up -d --force-recreate` or down/up).

---

## 2026-09-09 — Nav-fail recovery redesign + map colors + termination_reason

**Intent (confirmed):** Distinguish inaccessible NEW frontiers from stuck robot; theoretical DFS backtrack; log how runs end; clearer map colors.

**Behavior**
1. NEW goal Nav2 fail → theoretical `ComputePathToPose` to previous (last scan pose).
2. Prior reachable **and NEW unplannable** → mark NEW dead (inaccessible), continue.
3. Prior unreachable (or NEW still plannable) → thrash → deflate + physical return → restore inflation → one NEW retry; retry fail → mark dead; return fail → end episode `complete` with `termination_reason=stuck` (ablation cell still completed).
4. DFS parent hops: `BrainDecision.theoretical=true` (no physical nav).
5. Map dots: green unvisited-alive / yellow visited-alive / blue visited-dead / grey unvisited-dead.
6. `ExplorationStatus.termination_reason` + `run_metrics.json` field.

**Tests:** `test_nav_fail_policy`, brain theoretical/viz, maprender colors; explorer_mission colcon green.

---

## 2026-09-08 — Elytra: runs-per-brain input + Fresh default

**Change:** Ablation UI number field “Runs per brain” (default **2**, range 1–100) → `--n-runs-per-cell`. Campaign mode default is **Fresh** (was Resume). Restart Elytra `npm run dev` to pick up frontend/backend.

---

## 2026-09-08 — Spawn clearance, greedy green dots, ablation apply soft-fail

**Symptoms**
1. Greedy Nav Plan missing green frontier dots (VLM tree DFS still showed them).
2. Ablation `seed0`/`seed1` spawned at the same pose.
3. Smoke campaign: greedy OK; all VLM cells died on `apply_exploration_profile` (`/explore` param timeout / “start episode first”).

**Root causes**
1. `publishTree()` returned early when `frontierTree()` was null (greedy/graph).
2. Spawn used `np.random.seed` but Habitat samples via `pathfinder.seed` / C `rand`.
3. Brain is launch-only (`selected_brain.id`); `ros2 param set brain_id` does not switch brains. Apply after cell teardown raced and aborted the run.

**Fixes**
- `floor_constraint.select_spawn_with_clearance` + `habitat_engine`: `pathfinder.seed`, resample until clearance ≥ 0.4 m (fallback best).
- Brain `vizNodes()` + synthetic `FrontierTree` publish for non-tree brains.
- Orchestrator: wait until `brain_id` matches; retry apply; soft-fail if `/explore` still up; 5 s post-stop settle.

**Tests:** `test_floor_constraint` (11), `test_brain_wiring` (6), `*Viz*` gtests (5), full `explorer_mission` colcon tests green.

**Not done:** Re-run full 6-cell smoke; confirm spawn coords differ in Habitat logs.

---

## 2026-09-08 — Fresh ablation failed immediately on launch

**Symptom:** UI `Failed: Launching fresh campaign (ablation_run_<ts>)…`

**Cause:** Fresh CLI still tried to `rename(ablation_run → new_id)`; legacy folder was file-locked → `PermissionError`, child exited before writing progress.

**Fix:** Migrate bare `ablation_run/` only on Resume; Fresh ignores it. Permission errors on migrate are warnings, not fatal. Retry Fresh (Python fix is live; restart Elytra if you want the clearer failure detail).

---

## 2026-09-08 — Bare `ablation_run/` folder naming bug

**Symptom:** Resume campaign created `sim/data/experiments/ablation_run/` (no timestamp).

**Cause:** `smoke.yaml` placeholder `experiment_id: ablation_run` was used as-is on Resume. Elytra only passed `--experiment-id` when progress already had `ablation_run_<ts>`, so Python never minted a stamp.

**Fix:** Mint timestamp whenever id is bare `ablation_run`; Resume migrates existing `ablation_run/` → `ablation_run_<ts>/` before continuing. Restart Elytra backend to pick up runner changes.

---

## 2026-09-08 — Goal C polish: brains UI, visited≠dead, zero-inflation, short package names

**Intent:** Make ablations operable (pick brains), stop redundant 360° scans, escape corner traps after thrash, and keep artifact folders readable.

### What changed

| Area | Change |
|------|--------|
| **Ablation UI** | Checkboxes per `algorithms[].id`; `--algorithms` → `filter_algorithms` |
| **Visited vs dead** | Tree `visited` ≠ `fully_explored`; scan only on first visit (`shouldPerformFrontierScan`) |
| **Recovery** | After thrash ×5 → NavigateToPose with inflation 0 (Nav2 + mapper); else mark dead |
| **Naming** | Fresh → `ablation_run_<ts>/`; cell → `{algo}_seedN/`; `run_info.json` + `campaign_info.json` |

### Tests

- Elytra `ablationRunner` (algorithms + `ablation_run_` experiment-id)
- Pytest: `filter_algorithms`, `run_id_for`, `make_ablation_experiment_id`, package `run_info`
- Gtest: wall_unstick zero-inflation; frontier/brain visited≠dead + scan gate

### Note

`elytra-bridge/` is gitignored in this repo; UI/runner changes live on the local Elytra tree only. Habitat experiment + mission code is what we commit.

### Next

Live Fresh smoke with selected brains; confirm package layout + events on disk.

---

## 2026-09-08 — Goal C: swappable brains (implementation complete; smoke pending)

**Intent:** Ablations must compare real algorithms, not ROS param toggles on one tree+VLM loop.

### What we shipped

| Slice | Outcome |
|-------|---------|
| **C1 API** | `ExplorationBrain` + `createExplorationBrain`; flags `wantsVlmScores` / `usesFrontierTree` |
| **C2 DFS lift** | `vlm_tree_dfs` owns `FrontierTree` (attach, VLM wait/soft-fail, DFS, batch pick, backtrack) |
| **C3 thin node** | `explore_node` orchestrates only; param `brain_id` (default `vlm_tree_dfs`) |
| **C4 greedy** | True `greedy_nearest` — Euclidean nearest, **no tree, no VLM** |
| **C5 ablation** | `algorithms[].brain` → `/data/selected_brain.id` → `start_sim.sh` `brain_id:=`; greedy profile fixed |
| **Logging** | Msgs + logger: `exploration/brain/decision`, `graph_edges`, `vlm/choice` |
| **Graph / choice** | `vlm_frontier_graph` + `vlm_choice_dijkstra` (v1 proxies — see below) |
| **Smoke YAML** | `experiments/configs/smoke.yaml` → Fresh folders `ablation_run_<ts>` (4×1×2 = 8 cells) |

### Key files

- `explorer_mission/.../exploration_brain.hpp|.cpp` + `test_exploration_brain.cpp`
- `explore_node.cpp`, launch `brain_id` args
- `experiments/profiles.py`, `config.py`, `orchestrator.py`, `event_shapes.py`
- `sim/scripts/start_sim.sh`, `apply_exploration_profile.sh`, `experiment_event_logger.py`
- Msgs: `BrainDecisionEvent`, `BrainGraphEdges`, `VlmChoiceEvent`

### Tests

- Brain gtest **25/25** (in `habitat3-sim`)
- Pytest config / brain wiring / event shapes **32**

### Infra this session

- Elytra Bridge `npm run dev` (5173 / 8787)
- `habitat3-sim` up for colcon build/test

### Known limits (do not treat as thesis-final)

1. Graph edge costs = **Euclidean kNN**, not Nav2 path length  
2. Choice brain = **score-argmax** among Dijkstra candidates + logged prompt/response — not a true multi-image “pick one” VLM call yet  

### What did *not* happen yet

- Live 8-cell smoke campaign under Elytra Fresh/Resume  
- Verification of event fields inside packaged `logs/events.jsonl.gz` from a real run  

### Next

1. Run smoke (`smoke.yaml` / Fresh campaign)  
2. Spot-check packages for decision / graph_edges / vlm/choice  
3. Then: Nav2 costs + true VLM choice, or paper-eval scale (Goal 1)

---

## 2026-09-07 — Milestone B2.1 closeout (document + push)

**Shipped this arc:** run packages + resume/fresh campaigns, media finalize/cleanup, Elytra campaign radios, resilient tmux start, return-home abandon, DiscreteMove thrash unstick (BACK/FWD×growing, max 5). Docs: `FUTURE_GOALS.md`, `design_doc.md` recovery note.

**Do not commit:** `sim/data/experiments/` (gitignored), `aarush_thesis.pdf`, `desktop.ini`.

---

## 2026-09-07 — Thrash recovery: alternate back/forward with growing steps

When back is against the wall, pure reverse fails. Recovery now: BACK×1, FWD×1, BACK×2, FWD×2, BACK×3 (max 5), then mark. Still DiscreteMove only (no Nav2).

---

## 2026-09-07 — Reverse DiscreteMove recovery (replace gradient unstick)

**Problem:** Robot trapped in occluded map cells that look like walls; Nav2/clearance-gradient recovery could not path out.

**Fix:** On START_OCCUPIED / low clearance / NO_VALID_PATH, recover with DiscreteMove BACKWARD ×1 (no Nav2), retry goal, up to 5 times, then mark dead. `test_wall_unstick` 23/23.

---

## 2026-09-07 — Fix ablation seed0 tmux fail + seed1 return-home thrash

**Seed0:** `tmux kill-session` on the last session killed the server; immediate `new-session` → `server exited unexpectedly`. Fix: `sleep` + `tmux start-server` before `new-session`, verify `has-session`, retry up to 3× (kill-server recover).

**Seed1:** After child nav fail, `ReturnHomeGuard` stayed awaiting when return-home failed; loop only retried return-home (`cur=9 tgt=9`). Fix: skip nav if already within `goal_accept_radius_m`; abandon clears guard; `navigateToGoal` short-circuits near goals.

**Verify:** `test_tmux_start` 7/7; `test_return_home_guard` + `test_wall_unstick` pass; `explorer_mission` rebuilt.

---

## 2026-09-07 — Escalating unstick budget (max 5) then mark dead

**Bug:** After one failed unstick, `decideNavFailureRecovery(..., already_unstuck=true)` returned `mark=false` → explore loop re-selected the same child forever (greedy seed1 thrash).

**Fix:** Attempt budget (`unstick_max_attempts`, default 5). Each retry escalates: forward DiscreteMove steps = attempt+1, clearance target += 0.05 m, more micro-steps. Exhausted budget → `mark_frontier_dead=true`.

**Verify:** `test_wall_unstick` 22/22; rebuilt `explorer_mission` in container.

---

## 2026-09-07 — Resume vs fresh UI + package layout + interrupt cleanup

**Q0 (mtime):** Resume correctly skipped completed `vlm_dfs` cells; only greedy ran this afternoon — not a swapped order.

**Shipped:**
- Elytra: radio **Resume incomplete** / **Fresh campaign** → `--resume` or `--fresh --experiment-id-suffix <timestamp>`.
- Scratch files moved under run package: `.env`, `run_metrics.json`, `.episode_progress.json` (no more top-level `.env_*` / `*_metrics.json`).
- On stop/fail: `cleanup_run_media` tries encode leftover frames then deletes `media/frames/`; status `interrupted` when cancel detected.

**Still open (nav thrash):** `decideNavFailureRecovery` returns `mark_frontier_dead=false` after failed unstick when start still invalid — explore loop backtracks without killing the child → same target forever. Discuss before patching.

---

## 2026-09-06 — Fix unplayable ablation timelapse MP4s

**Symptom:** `map_timelapse_10x.mp4` was 0 bytes / `moov atom not found`.

**Causes:** (1) live ffmpeg JPEG pipe promoted empty/truncated files; stderr discarded; (2) odd frame heights broke libx264 yuv420p; (3) `docker exec` + `nohup &` often reaped sidecars when the exec returned.

**Fix:** dump `frames/frame_XXXXXX.jpg` during the run → single ffmpeg encode at finalize (even dims, `.encoding.mp4` temp, `+faststart`, only promote if size OK); launch sidecars with `docker exec -d`; wait 8s on stop for finalize.

---

## 2026-09-06 — Ablation 4/4 failed: conda python3 vs rclpy

**Symptom:** All smoke runs `status=error`. Tmux log full of `rcl_shutdown already called` / KeyboardInterrupt / Nav2 destroying — looked like a stack crash.

**Actual root cause:** Orchestrator `docker exec … python3 experiment_collect.py` resolved to **`/opt/conda/bin/python3` (3.14)**. ROS Jazzy `rclpy` is built for **system `/usr/bin/python3` (3.12)** → `ModuleNotFoundError: rclpy._rclpy_pybind11`. Teardown spam was just `stop_sim` interrupting a half-started episode.

**Fix:** Use `/usr/bin/python3` for collector + media/event sidecars in `experiments/orchestrator.py` (same rule as `start_sim.sh` PATH sanitize).

---

## 2026-09-06 — Ablation artifact packages + crash-safe resume

### What shipped

- Per-run package under `sim/data/experiments/<exp>/<run_id>/`: `manifest.json`, metrics CSVs/JSON, media (final PNGs + 10× timelapse), gzipped event JSONL.
- Sidecar container scripts: `experiment_media_recorder.py`, `experiment_event_logger.py` (started by orchestrator during collection).
- Offline viz: `experiments/render_run.py` → `figures/*.png`.
- Resume: `experiment_state.json`, SQLite WAL + `synchronous=NORMAL`, orphan `running` → `interrupted`, skip completed; CLI `--resume`/`--fresh`; Elytra progress fields `completed_prior`/`remaining`/`resumed`.

### Notes

- Prefer ≤20 MB/run (JPEG q~60, single side-by-side MP4); hard budget 50 MB with `--grid-only` fallback on recorder.
- Measured 15‑min smoke size still TBD once a real episode package is produced.

---

## 2026-09-06 — Session closeout (stepping-off point)

### Shipped this arc (summary)

| Area | Outcome |
|------|---------|
| Mapping speed | C++ `known_pose_pc_mapper` (subsample 8, pose gate, early-stop carve); grid inflate **0.05 m** |
| IPC latency | Async coverage worker + cached GT/navmesh; `get_coverage_stats` non-blocking |
| Discrete motion | `turn_over_drive_ratio` (default 1.0) so sharp `|ang|/|lin|` turns instead of driving into walls |
| Nav recovery | Wall-unstick (clearance / START_OCCUPIED); return-home guard; stuck 1 m / 60 s / 300 s total |
| Nav2 costmaps | Inflation **0.30 → 0.15 m** (global + local) |
| Instrumentation | Removed all TEMP timing CSVs; removed TEMP wall-collision diag after root cause (curvature quantization) |

### Live stuck case (same day, post-unstick)

- Phase: return-home to root `(0,0)` from `(0.32, -5.73)`.
- Planner: `NO_VALID_PATH` (208) — NavFn “legal potential found” but path extract failed.
- Occupancy BFS robot→origin: **connected**; both cells free. Failure attributed to **inflated costmap**, not raw `/grid_map`.
- Unstick did **not** run: clearance **0.259 m** ≥ gate **0.25 m**.
- Mitigation shipped afterward: inflation 0.15 m. Residual: consider treating near-threshold `NO_VALID_PATH` as unstick-worthy.

### Memory audit (not fixed yet)

Highest-risk unbounded / churn sources for long episodes:

1. Bridge JPEG pool unbounded queue (`explorer_bridge_node._enqueue_jpeg`).
2. Coverage worker full-map realloc loop (`habitat_engine._coverage_loop`).
3. `maprender_node.trajectory` never trimmed.

See FUTURE_GOALS § Open goals → Runtime robustness.

### Docs / cleanup at closeout

- FUTURE_GOALS rewritten: Goal A + B v1 archived; open work is paper eval + robustness.
- TEMP wall-collision diag module and call sites deleted (behavior of DiscreteMove / cmd_vel unchanged aside from no CSV/WARN spam).

### Next section of the project

Start from FUTURE_GOALS open goals: (1) paper-ready eval FOV/plots/greedy, (2) memory/robustness pass, then scale ablations.

---

## 2026-09-06 — Wall unstick on invalid Nav2 start

### Symptom

Robot wedged near wall → start in lethal/inflation → every NavigateToPose fails → explore marked all frontiers dead.

### Fix

- `wall_unstick`: clearance-to-occupied + gradient DiscreteMove recovery
- Gate: unstick if `error_code==START_OCCUPIED (205)` **or** clearance `< unstick_min_clearance_m` (default 0.25)
- Mark frontier dead mainly on `GOAL_OCCUPIED` / `NO_VALID_PATH` (after unstick); **do not** mark when start still invalid after unstick
- `Nav2Navigator` surfaces `lastErrorCode()` from NavigateToPose result
- Wired via `navigateWithUnstickRecovery` for child/batch/backtrack/return-home

### Params

`unstick_min_clearance_m` (0.25), `unstick_max_steps` (8)

### Verify

`test_wall_unstick` — 17 passed; rebuild explore_node and restart episode.

---

## 2026-09-06 — cmd_vel |ang|/|lin| turn-over-drive ratio

### Symptom

Planner path curved around wall; discrete bridge kept `FORWARD` while `ang_z≈0.47` with `lin=0.25` → Habitat `collided=1` then stuck.

### Cause

Linear-first `cmd_vel_to_intent` ignored angular whenever `|lin| > 0.03` (intentional fix for angular-first wiggle).

### Fix

`turn_over_drive_ratio` default **1.0**: if `|ang|/|lin| >= 1.0` and angular above threshold → turn; else drive. Mild RPP (~0.48) still drives; wall-hit logs (~1.5–2.0) turn. ROS param on `cmd_vel_to_discrete`.

### Verify

`test_cmd_vel_to_discrete.py` — 16 passed (incl. high-curvature turn + below-threshold stays forward).

---

## 2026-09-06 — Remove stack timing + TEMP wall-collision diag

### Shipped

- Removed all TEMP timing CSV instrumentation (motion / IPC / cmd_vel / nav / depth) — behavior unchanged
- TEMP wall-collision diagnostics added for the discrete-vs-plan wall bump (CSV under `/data/`)

### Follow-up

Root cause was linear-first `cmd_vel` quantization (fixed via `turn_over_drive_ratio`). TEMP wall-collision diag **removed at 2026-09-06 closeout** once the fix landed.

---

## 2026-09-06 — Async coverage worker (non-blocking IPC)

### Shipped

- `habitat_engine.py`: background `Coverage worker` loop refreshes coverage cache continuously
- IPC `get_coverage_stats` returns **latest cache** immediately (no 444 ms accept-loop stall)
- Cached navmesh `get_topdown_view` + GT floor area (avoid double rasterize)
- Reveal flood-fill runs **off** the sim lock; sim lock only for brief Habitat API access
- Restart episode to load engine changes

---

## 2026-09-06 — Inflation half + full-stack TEMP timing

### Shipped

- Grid map `obstacle_inflation_m`: **0.10 → 0.05** (launch + mapper defaults)
- TEMP stack timing CSVs under `/data/` (host `sim/data/`):
  - `temp_motion_timing.csv` — DiscreteMove: ipc_step / get_obs / ros_publish
  - `temp_habitat_ipc_timing.csv` — engine: encode vs sim_step vs handler
  - `temp_cmdvel_timing.csv` — DiscreteMove goal RTT + interval gate
  - `temp_nav_timing.csv` — NavigateToPose wall duration / outcome
  - (existing) `temp_depth_timing.csv`

### Note

Restart episode so habitat_engine + launch inflation reload.

---

## 2026-09-06 — C++ depth→grid mapper (speed pass)

### Shipped

- Converted `explorer_bridge` to **ament_cmake + ament_cmake_python** hybrid
- New C++ lib + node `known_pose_pc_mapper_node`:
  - `OccupancyMap`, in-place Bresenham with **early stop on OCCUPIED**
  - `subsample` default **8**
  - Pose gate: integrate only if Δxy ≥ **0.25 m** or |Δyaw| ≥ **0.17 rad**
- Launch + design_doc updated; Python PC mapper entry point removed (file kept for reference)

### Verify

```bash
colcon build --packages-select explorer_bridge --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
colcon test --packages-select explorer_bridge --ctest-args -R 'test_pc_occupancy|test_pose_gate'
# 7 + 6 gtests passed
```

### Note

Build must use system Python (`-DPython3_EXECUTABLE=/usr/bin/python3`) — conda python lacks `catkin_pkg`.

---

## 2026-09-06 — Depth timing + stuck failsafe (1 m / 60 s, 5 min hard)

### Shipped

- **TEMP depth→grid stage timing** in `known_pose_pc_mapper_node.py` + `pc_to_occupancy.py`
  - Stages: decode, signature, skip_check, project_prepare, mark_occupied, bresenham_carve, publish_inflate, publish_tolist
  - Throttled ROS log every ~2 s with prefix `TEMP_DEPTH_TIMING` (mean/max ms, skip vs integrate, avg prepared rays, grid size)
  - Delete after profiling — do **not** treat as permanent API
- **Stuck failsafe policy** via `stuck_progress.hpp` (`StuckProgressTracker` + constants)
  - Hard total timeout: **120 s → 300 s**
  - Stuck distance: **0.1 m → 1.0 m** (still 60 s window)
  - Wired through `Nav2Navigator` + `explore_node`; Nav2 `required_movement_radius: 1.0`

### Verify

- `colcon build --packages-select explorer_mission` OK
- gtest `test_stuck_progress`: 8 passed
- pytest `test_nav2_params.py`: 18 passed; `test_pc_to_occupancy.py`: 12 passed

### Next

- Run an episode and read `TEMP_DEPTH_TIMING` logs to decide downsample vs GPU (or publish path) before adding a speedup config

---

## 2026-08-31 — Goal B v1: batch experiment CLI + SQLite

### Shipped

- **`experiments/`** — YAML matrix, SQLite (`sim/data/experiments/results.sqlite`), revisit histogram, aggregate CLI
- **`run_experiment.py`** — host orchestrator (docker tmux start/stop, profile apply, metrics collect)
- **`experiment_collect.py`** — container waiter on `exploration/status`, trajectory + coverage time series
- **`apply_exploration_profile.sh`** — VLM-default vs greedy (lowest-first) profiles
- **`HABITAT_SPAWN_SEED`** in `habitat_engine.py` for repeatable spawns
- 22 host pytest tests green under `experiments/tests/`

### Verify

```bash
cd habitat3-exploration
python experiments/run_experiment.py experiments/configs/smoke.yaml --dry-run
python -m pytest experiments/tests/ -q
# Full matrix (requires habitat3-sim running):
python experiments/run_experiment.py experiments/configs/smoke.yaml
python experiments/aggregate_results.py smoke_vlm_vs_greedy_2026q3
```

### Open

- 90° privileged FOV mode; plot export; Elytra "Start ablation" button

---

## 2026-08-28 — Return-home guard (cascade frontier exhaustion)

### Shipped

- **`ReturnHomeGuard`** (`return_home_guard.hpp`) + gtests — blocks sibling frontier selection after child nav failure until return to scan node succeeds.
- **`explore_node`**: `returnToScanNodeWithRetry` (default 20 attempts); batch + DFS child paths use guard; only failed child marked `fully_explored`.
- Elytra Bridge restarted; `habitat3-sim` container brought up for episode watch.

### Verify

```bash
docker exec habitat3-sim bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /opt/explorer_workspace/ros_workspace/install/setup.bash && \
   cd /opt/explorer_workspace/ros_workspace && colcon test --packages-select explorer_mission'
```

Episode: Connect Elytra → Run Exploration Episode → confirm nav failures no longer wipe sibling frontiers in one loop.

### Next (FUTURE_GOALS)

- Goal A gate: episode map quality check with PC mapper on lower-floor scene.
- Goal B: SQLite batch orchestrator (after mapping gate).

---

## 2026-08-26/27 — Session closeout: Goal A PC map + Nav2 fail-fast + open issues

### Shipped this session

1. **Goal A (A1) — point-cloud → `/grid_map`**
   - `known_pose_pc_mapper_node` + `pc_to_occupancy` / `depth_projection`
   - Wall band **z ∈ [0.05, 1.0] m**; floor/ceiling/tall hits carve free only
   - Launch default `use_pc_mapper:=true` (rollback `:=false`)
   - **FREE never overwrites OCCUPIED** (near wall + far wall / table underside)

2. **Exploration Status HUD** — Elytra view `/exploration/debug/status_img`; reconnect Elytra after `project.yaml` view changes (Stop/Run episode alone does **not** reload views)

3. **Nav2 fail-fast** — `navigate_to_pose_no_recovery.xml` (no Spin/Wait/BackUp); planner `tolerance` **1.0** m; explore already `markFullyExplored` on nav fail

4. Earlier in the day (same working tree): Habitat **privileged coverage** IPC for coverage chart (not laser `/grid_map` area)

### Important lessons learned

| Lesson | Detail |
|--------|--------|
| Laser band ≠ map authority | Thin upper-third laser was the wrong primary mapper; full FOV + height band is correct for walls without floor phantoms |
| 2D ray order matters | Farther PC ray used to paint FREE through nearer OCC; sticky occupied is the right 2D policy |
| Pirouette ≠ always SM | HUD: `scanning`+`rotate_360` = explore; `navigating`+spin = Nav2 recovery (stock BT) |
| Plan fail root cause | Navfn `allow_unknown:false` + frontier midpoints on free↔unknown → `Failed to create plan`; recovery thrash was a *symptom* |
| Fail-fast side effect | Killing recovery lets explore mark many frontiers dead **from a bad pose** before returning to a sane parent — see open issue below |
| Elytra views | `project.yaml` views load on **Connect**, not on Run Episode |
| Stop Episode spam | Python nodes double-`rclpy.shutdown()` → `rcl_shutdown already called` exit 1 noise (cosmetic; fix later) |
| PC mapper stamps | Frequent `No /odom with exact depth stamp` defers frames → free carve lags → worsens plan connectivity |

### OPEN — cascade frontier exhaustion (fix next session)

**Symptom:** After no-recovery BT, if the robot is in a pose where *many* frontiers are currently unplannable (trapped pocket, incomplete free corridor, stamp-lagged map), explore marks child after child `fully_explored` back-to-back and wipes a batch of still-valid frontiers.

**Why (current code):** On nav fail we `markFullyExplored(child)` then *attempt* `navigateToPosition(current)` (return to scan node). With fail-fast BT, that return can also fail immediately; loop `continue`s and `selectNextChild` from the **same bad pose**, exhausting siblings.

**Working idea (user + agree):** Treat plan-fail as “this frontier is dead *from here*” but **require a successful return to the parent/scan node before selecting another frontier**. That return is the useful recovery (moves somewhere known), without Spin/BackUp thrash into walls.

**Sketch for next session:**

1. On NavigateToPose fail to child: mark **only that** child exhausted.
2. **Block** further child selection until return-to-parent succeeds (retry return; optional soft recovery BT *only* for return-home, or discrete backtrack).
3. Only after pose ≈ parent: run detect/select again (map may have improved).
4. Guardrails: max consecutive plan-fails before forcing a 360 scan / map refresh; never mark *unattempted* siblings dead.

**Alternatives considered:** snap goals into free space; temporary `allow_unknown` corridor; re-enable limited recovery only when planner recovery would help — still secondary to “home first.”

### Ops at closeout

- Commit + push this session’s work
- `docker compose … down` + stop Elytra `npm run dev`

---

## 2026-08-26 — Goal A v1: point-cloud occupancy mapper (height band 0–1 m)


### What shipped
- **`known_pose_pc_mapper_node`**: full-depth FOV → `/grid_map` (replaces laser mapper when `use_pc_mapper:=true`, default).
- **Wall band**: mark OCCUPIED only for hits with base/map **z ∈ [0.05, 1.0] m** (above floor, at/below robot height). Floor, ceiling, and tall clutter above 1 m carve free space but do not paint phantom walls.
- **`/scan`** kept for Nav2 local obstacles; mapping authority is the PC path.
- Pure-Python tests: `test_pc_to_occupancy.py` (10/10 green with `--noconftest` on host).

### Key files
- `depth_projection.py`, `pc_to_occupancy.py`, `known_pose_pc_mapper_node.py`
- Launch: `nav2_exploration.launch.py` — `use_pc_mapper` feature flag (rollback: `false` → old `known_pose_mapper`).

### Verify
```bash
cd habitat3-exploration/ros_workspace/src/explorer_bridge
PYTHONPATH="test:." python -m pytest test/test_pc_to_occupancy.py -q --noconftest
```
In container: rebuild `explorer_bridge`, run episode, inspect Grid Map view for wall quality vs floor phantoms.

---

## 2026-08-26 — Exploration Status HUD (spin-loop diagnosis)

### Why
In-place 360° loops can be either `explore_node` `rotate_360` (scan after moving >0.5 m) or Nav2 recovery while `navigating`. Need a live phase view, not just logs.

### What
- Elytra view **Exploration Status** ← `/exploration/debug/status_img`
- `explore_node` now publishes `rotate_360 first scan` / `rotate_360 (moved >0.5 m)` / `rotate_360 done` on `/exploration/status`

### How to read
- Phase **SCANNING** + detail `rotate_360 …` while spinning → state machine
- Phase **NAVIGATING** / **BACKTRACKING** while spinning → Nav2 path/recovery

---

## 2026-08-26 — Nav2: fail-fast on plan miss (no recovery thrash)

### Symptom
Unreachable frontiers → `Failed to create plan` → Spin/Wait/BackUp loop for ~20s; path frozen; robot pirouettes / backs into walls.

### Fix
- BT: `config/navigate_to_pose_no_recovery.xml` (no Spin/BackUp/Wait/RecoveryNode); wired via `default_nav_to_pose_bt_xml`
- Planner `tolerance` 0.5 → **1.0** m
- Explore already `markFullyExplored` on NavigateToPose failure — now returns quickly so the next frontier is tried

### Ops
Stop → Run Episode (rebuilds explore_node + reloads Nav2 params/BT).

### Follow-up
See session closeout **OPEN — cascade frontier exhaustion**.

---

## 2026-08-26 — PC mapper: FREE must not erase nearer OCCUPIED

### Symptom
A farther 2D ray (far wall, or horizon free-carve) painted FREE through a nearer wall-band hit, so tables / near walls disappeared when anything behind them was integrated later.

### Fix
Mark all wall-band endpoints OCCUPIED first, then carve FREE only into cells that are not already occupied.

### Verify
`PYTHONPATH="test:." python -m pytest test/test_pc_to_occupancy.py -q --noconftest`

---

## 2026-08-16 — Coverage chart false 1.00 (laser vs navmesh GT)

### Symptom
Coverage-vs-distance capped at **1.00** while frontiers / new area kept growing.

### Root cause
Live snapshot: `mapped≈146 m²` from laser `/grid_map` (free+occ) vs Habitat navmesh GT `≈84 m²`. Ratio clamped to 1. Max navmesh GT (all floors OR’d) is still only `≈95 m²` — laser free alone was `≈105 m²` (inflation, non-navmesh free, stair-void bleed). **Not** a small GT arithmetic bug; numerator and denominator were different maps.

### Fix
- Habitat IPC `get_coverage_stats` → explored free+walls on privileged reveal map + same-slice GT.
- `coverage_metrics_node` uses that pair (odom still for distance); stop using `/grid_map` for coverage area.
- Rebuild `explorer_mission` + `explorer_bridge` (install copies node script).

### Verify
- pytest coverage + IPC: 35/35
- Offline engine: explored 23.9 / GT 84.1 → ratio 0.285 (≤1); grows with motion.

### Ops
Stop → Run Episode so habitat_engine loads new IPC and coverage node restarts.

---

## 2026-08-16 — Ground-floor spawn + no stairs (JmbYfDe2QKZ)

### Symptom
Default Habitat spawn on Matterport **JmbYfDe2QKZ** put the agent on the **upper** floor (~y=2.67). Stair flights stayed walkable under stock `agent_max_climb=0.2`.

### Root cause
- Shipped `.navmesh` default agent pose is island 1 (upper).
- Island 1 spanned y≈0.5–2.9 (stairs + upper). Ground floor is separate island 0 (~y=0.07).

### Fix
- `sim/scripts/floor_constraint.py` — `select_ground_floor_island` (lowest mean Y among large islands).
- `habitat_engine.py` — on init/reset: rebake navmesh with `HABITAT_AGENT_MAX_CLIMB=0.15` (disconnects stairs), then spawn on ground island.
- Env knobs in `sim/.env.example`: `HABITAT_LOCK_GROUND_FLOOR`, `HABITAT_AGENT_MAX_CLIMB`, `HABITAT_GROUND_MIN_ISLAND_AREA`.

### Verify
- `/usr/bin/python3 -m pytest /workspace/scripts/test_floor_constraint.py -q` → 8/8
- Integration: spawn y 2.67 → 0.07; no geodesic path ground→upper after rebake.

### Closed from backlog
- **JmbYfDe2QKZ spawn floor** (+ cannot climb stairs via navmesh).

### Next backlog (priority)
1. **VLM openness calibration** — scores cluster ~3–4.
2. **Point-cloud mapping** — walls still weak on laser band alone.
3. Secondary: mapper stamp deferrals, costmap TF noise, birdseye per scene, image rebuild after C++ (#9).

---

## 2026-07-27 — Day closeout: scene selector, coverage graph, MP3D default, parenting fix

Session landed backlog **#2** and **#3** from the 2026-07-22 closeout, fixed nearest-parent toggle behavior, switched default scene to Matterport **JmbYfDe2QKZ**, and documented per-device MP3D download (ToS-safe, not in git/image).

### Landed


| Item                         | What                                                                                                                                                                                                                                                        |
| ---------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **#3 Scene selector**        | Elytra Project Actions dropdown; `GET/PUT /sim/habitat-scene`; `sim/data/selected_scene.path` → `start_sim.sh` exports `HABITAT_SCENE`; Stop+Start on change if episode running.                                                                            |
| **#2 Coverage vs distance**  | `coverage_metrics_node` publishes JPEG chart on `/exploration/debug/coverage_vs_distance_img`; dashboard view in `project.yaml`. Metrics: odom path length vs **mapped area (free+occupied) / GT mappable (floor+walls)** via Habitat `get_floor_area` IPC. |
| **Coverage monotonicity**    | Numerator counts free **and** occupied (100); GT includes navmesh floor + adjacent walls so coverage does not drop when free cells become walls.                                                                                                            |
| **Chart labels**             | X: “Distance traveled (m)”; Y: “Coverage (mapped / GT)” + tick values.                                                                                                                                                                                      |
| **Default scene MP3D**       | `JmbYfDe2QKZ` default in allowlist, `habitat_engine.py`, `selected_scene.path`, Elytra UI.                                                                                                                                                                  |
| **MP3D per-device download** | `sim/scripts/download_mp3d_habitat_scene.py` — HTTP Range extract of one house from `mp3d_habitat.zip` (~200 MB, not full 16 GB). README + `download_data.sh` reminder when `.glb` missing.                                                                 |
| **Nearest-parent OFF fix**   | `FrontierTree::resolveFrontierParentId`: when toggle off, parent = current scan node only; batch “navigate to last-batch child” gated to ON only. Elytra re-applies exploration policy after Run Episode (retries until `/explore` up).                     |




### Verify / ops

- Elytra `npm test`: 45/45 (habitat scene + exploration policy harness).
- Container pytest `test_coverage_metrics.py`: 20/20; gtest `test_frontier_tree`: 18/18.
- MP3D assets live on **host** `sim/data/scene_datasets/mp3d/JmbYfDe2QKZ/` (gitignored), bind-mounted to `/data` — **not** in Docker image. New machine: run `download_mp3d_habitat_scene.py --i-agree-to-mp-tos` after Matterport access.
- After C++ explore_node changes: in-container `colcon build --packages-select explorer_mission` then Stop → Run Episode.



### Closed from 2026-07-22 backlog (do not re-queue)

- **#2** Coverage vs distance dashboard panel.
- **#3** Scene selector dropdown.
- **#1** VLM mass-timeout verify — treated as done earlier session (not re-tested this session).



### Next backlog (priority)

1. ~~**JmbYfDe2QKZ spawn floor**~~ — done 2026-08-16 (ground island spawn + climb rebake).
2. **VLM openness calibration** (#4) — scores cluster ~3–4.
3. **Point-cloud mapping** (#5) — walls still weak on laser band alone.
4. Secondary: mapper stamp deferrals, costmap TF noise, birdseye per scene, image rebuild after C++ (#9).



### Explicitly not in repo (ToS)

- Matterport mesh files under `sim/data/` — each developer downloads locally; see README “Matterport3D default scene”.

---



## 2026-07-22 — Day closeout: next-session backlog

Good stopping point after VLM queue/timeout soft-fail fixes. Container rebuilt with
`VLM_LOCAL_TIMEOUT_S=90`, `VLM_MAX_WORKERS=2`.

### Verify first (regression)

1. **VLM mass-timeout fix** — Confirm no `dropping batch`, fewer Ollama read timeouts, and failures soft-fail to score **1** (not permanent kill via score 0). If still timing out → try `VLM_MAX_WORKERS=1`.



### Features to implement

1. **Coverage vs distance dashboard view** — Extra sim-dashboard panel: realtime graph of **meters traveled** vs **grid-map free-area coverage / Habitat ground-truth floor area** for the active scene.
2. **Scene selector dropdown** — Project Actions control to pick different Habitat environments (reload/restart episode on change).



### Research / quality (from journal, still open)

1. **VLM openness calibration** — Scores still cluster ~3–4; want a usable 1–4 mix (prompt / examples / temperature / prior).
2. **Stronger mapping (point cloud)** — Laser/depth band walls still weak; consider depth **point-cloud** mapping instead of (or in addition to) thin laser band.



### Noise / polish (secondary)

1. `known_pose_mapper` exact-stamp cache deferrals under load.
2. Costmap TF “timestamp earlier than transform cache” (`base_link`).
3. Birdseye / chase-camera orientation check per scene.
4. After durable C++ fixes: rebuild `habitat3-exploration:latest` so **Shutdown** (`compose down`) does not lose `install/` (see note below).
5. Push outstanding `elytra-bridge` commits when ready (nested repo).



### Image rebuild note (backlog #9)

`sim/scripts/` and many Python packages are **bind-mounted** live into the container.
Compiled C++ under `ros_workspace/install/` is **inside the container filesystem**, baked into the Docker image when you build it.

- **Stop → Run Episode** / in-container `colcon build`: fine for the current container.
- **Shutdown** / `docker compose down` + next Connect: Docker creates a **fresh** container from `habitat3-exploration:latest`. That image may still have an **old** `install/` unless you ran `docker compose build` (or equivalent) after the C++ change.

So #9 is optional housekeeping: after a C++ fix you care about surviving Shutdown, rebuild the image once. Day-to-day iteration can keep using in-container `colcon build`.

### Closed this closeout (do not re-queue)

- **Depth / free-space classifier / floor in laser** — Solved by no longer picking up the floor in the laser scan (`band_anchor: upper_third` / related depth-band work).
- **Early exploration stop with unknown left** — No longer an issue (blacklist / `raw_frontiers=0` premature stop).
- Teleop `docker exec` latency — dropped from backlog (not a priority).



### Explicitly done (do not re-queue)

~1 m goal accept · DFS highest/lowest toggle · unknown=lethal · same-batch dedupe · nearest-parent (prev batch) · green tree edges · early VLM nav · VLM batch queue · Ollama worker/timeout soft-fail · 360° spin hysteresis · drive-first discrete bridge.

---



## 2026-07-22 — Persistent VLM mass-failures (timeouts → dead frontiers)



### Symptom

Logs filled with:

- `VLM rating already in flight; dropping batch`
- `Ollama ... Read timed out (read timeout=30.0)` then `defaulting score=0`
- Many frontiers scored 0; exploration collapses. Costmap TF / known_pose_mapper noise secondary.



### Root cause (chain)

1. Early-nav + new detect published another FrontierViews while the prior VLM goal was still running → **client dropped** the batch.
2. `vlm_node` ran up to **8 concurrent** Ollama VL requests; laptop Ollama couldn't keep up → mass 30s timeouts.
3. Timeout/failure mapped to **score=0**, and `setOpennessScore(..., 0)` sets `fully_explored=true` → frontiers **permanently killed**.



### Fix


| Change                                             | File                                                 |
| -------------------------------------------------- | ---------------------------------------------------- |
| Queue batches instead of drop                      | `frontier_vlm_client_node.cpp`                       |
| Default `VLM_MAX_WORKERS=2`, timeout 90s           | `vlm_node.py`, `ollama.py`, compose / `.env.example` |
| Rating failure → soft-fail **score=1** (not 0)     | `vlm_node.py`                                        |
| Explore wait timeout soft-fails unrated to 1       | `explore_node.cpp`                                   |
| Streamed scores apply immediately in `vlmScoresCb` | `explore_node.cpp`                                   |




### Ops

Rebuild `explorer_mission` in container; Stop → Run episode. If `sim/.env` still has `VLM_LOCAL_TIMEOUT_S=30`, bump to 90 or remove the override. Optional: `VLM_MAX_WORKERS=1` if timeouts persist.

### Not the main failure

TF "earlier than transform cache" and `known_pose_mapper` exact-stamp deferrals are noisy but not what was zeroing frontiers.

---



## 2026-07-22 — Session: goal accept, DFS order, unknown lethal, motion stuck



### Landed


| Item                 | What                                                                                                                                       |
| -------------------- | ------------------------------------------------------------------------------------------------------------------------------------------ |
| **~1 m goal accept** | Mission-side `Nav2Navigator::goal_accept_radius_m` (default 1.0). **Not** Nav2 `xy_goal_tolerance` (see below).                            |
| **DFS child order**  | `selectNextChild(..., prefer_highest=true)` default; ROS param `dfs_prefer_highest_openness`; Elytra oneshots (to become a single toggle). |
| **Unknown = lethal** | Navfn `allow_unknown: false`. Frontiers still on `/grid_map` free↔unknown.                                                                 |
| **Yaw twitch**       | Turn-direction hysteresis in `cmd_vel_to_intent`; `rotate_to_heading_min_angle` 1.047→0.4.                                                 |
| **Sit on blue path** | Root cause + fix below.                                                                                                                    |




### Critical bug: `xy_goal_tolerance: 1.0` froze the robot

**Symptom:** Valid blue `/plan`, robot stationary, `/cmd_vel` ≈ `angular=0.001`, `Passing new path`, then stuck-timeout cancel (code 6).

**Cause:** RPP reuses goal-checker `xy_goal_tolerance` as `goal_dist_tol_` for **rotate-to-goal-heading**. Lookahead carrot is only 0.3–0.9 m, so with tolerance 1.0 the controller *always* thought it was near the goal, rotated to goal yaw, and never drove.

**Fix:** Keep Nav2 `xy_goal_tolerance: 0.25` (**must stay** `< min_lookahead_dist`). ~1 m acceptance is only in `Nav2Navigator`.

**Do not re-try:** Raising Nav2 `xy_goal_tolerance` to ~1 m to “accept early.”

### Also observed (not fully fixed this session)

- Ollama `Read timed out (30s)` under 8-way parallel frontier rating → score 0 / drop children.
- VLM scores still cluster 3–4 (calibration backlog).
- `known_pose_mapper` exact-stamp cache full + costmap TF “earlier than transform cache” noise.



### Next backlog (this session) — in progress / landed

1. DFS highest/lowest as **one Elytra toggle** (like Real-time motion) — UI + `/sim/exploration-policy`.
2. Full 360° spin — hysteresis capped at ~180° committed turn then allow weak flip.
3. **Same-batch frontier dedupe** (~1 m) via `dedupeContoursByMidpoint`.
4. Later: laser scan / walls weak — consider depth point-cloud mapping.
5. Nav Plan view: thin **green** parent→child tree edges.
6. Toggle: attach new frontier to **nearest node from a previous batch** (default on).
  First detect round → all children of root (only prior node).
7. **VLM partial scores**: `vlm_node` streams each rating; explore early-nav when score ≥ 3.



### Ops

Stop → Run after Nav2 YAML / explore_node C++ changes. Reconnect Elytra when `project.yaml` / UI toggles change.

---



## 2026-07-22 — Robot sits on blue path (xy_goal_tolerance broke RPP)



### Symptom

Valid global plan (blue line) but robot never moves; `/cmd_vel` ≈ 0;
`Passing new path` then `NavigateToPose stuck timeout` / cancel (code 6).

### Cause

`xy_goal_tolerance: 1.0` is reused by RPP as `goal_dist_tol_` for
**rotate-to-goal-heading**. Lookahead carrot is only 0.3–0.9 m, so the robot
was *always* in rotate-to-goal mode and never commanded forward.

### Fix

1. Revert Nav2 `xy_goal_tolerance` to `0.25` (must stay `< min_lookahead_dist`).
2. Keep ~1 m acceptance in `Nav2Navigator` via `goal_accept_radius_m` (default 1.0).



### Ops

Stop → Run (Nav2 YAML + rebuild explore_node).

---



## 2026-07-22 — Yaw twitch: pure-rotate ±0.1 oscillation



### Symptom

Robot twitches around a heading (no XY progress); Nav2 spam
`Passing new path`; NavigateToPose aborts (code 6 = ABORTED).

### Cause

Live `/cmd_vel` was pure `angular.z=±0.1`, `linear=0` (RPP rotate-to-heading
with `rotate_to_heading_min_angle=±60°`). Discrete 10° left/right canceled;
stuck timeout aborted.

### Fix

1. Turn-direction hysteresis in `cmd_vel_to_intent` (ignore weak opposite
  angular below 0.2 rad/s once a turn direction is committed).
2. `rotate_to_heading_min_angle` 1.047 → 0.4 so RPP starts driving sooner.



### Ops

Stop → Run (Python bind-mounted; Nav2 YAML needs episode restart).

---



## 2026-07-22 — Goal 1 m / DFS order toggle / unknown lethal

Landed backlog items 1–3 from 2026-07-21 closeout.

### Changes

1. **~1 m goal acceptance** — `nav2_params.yaml` `xy_goal_tolerance: 0.15` → `1.0` (Habitat step is 0.25 m; tight XY caused orbiting).
2. **DFS child order toggle** — `FrontierTree::selectNextChild(..., prefer_highest=true)` default highest-first; `/explore` param `dfs_prefer_highest_openness` with live `on_set` callback; Elytra oneshot buttons **DFS Highest First** / **DFS Lowest First** → `set_dfs_order.sh`.
3. **Unknown = lethal** — Navfn `allow_unknown: false`. Frontiers still use `/grid_map` free↔unknown (unchanged).



### Tests

- `test_nav2_params.py`: xy≈1 m + allow_unknown false (pos/neg)
- `test_frontier_tree` gtest: highest default, lowest mode, skip unrated/explored
- `test_dfs_order_buttons.py`: button + script guards
- `colcon build/test explorer_mission` green in container



### Ops

Reconnect Elytra (new buttons in `project.yaml`). Stop → Run episode so Nav2 YAML + rebuilt explore_node load.

### Still open

1. VLM openness calibration (scores cluster 3–4).

---



## 2026-07-21 — Day closeout: mapping → Nav2 motion → dashboard (session summary)

Long session landing a working discrete-step exploration loop with VLM-rated
frontiers, usable maps, and a stable Nav2 bringup. End state: robot plans a
blue path and **walks** along it (drive-first discrete bridge), grid/nav-plan
views are split, walls are inflated ~10 cm, and a Current Frontier debug panel
shows score + reasoning.

### What worked


| Area                     | Outcome                                                                                                                                                                                 |
| ------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Depth → scan band**    | Phantom walls from floor hits fixed with `band_anchor: upper_third` (camera ~0.1 m). Dropped failed July `free_near_eps` clip. Habitat `depth.far=50`, sat→NaN, mapping `range_max=10`. |
| **Frontiers after 360°** | Split radii: `frontier_exclusion_radius=1.0` vs `frontier_detection_radius=50.0` (same 5 m for both had wiped the frontier ring).                                                       |
| **VLM truncated JSON**   | Score-first prompt, `num_predict=192`, regex `"score": N`, per-frontier default 0 on parse failure (batch no longer aborts).                                                            |
| **TF keepalive**         | 30 Hz **TF-only** (no `/odom`) during DiscreteMove — stops future-stamp spam without flooding mapper exact-stamp cache.                                                                 |
| **Discrete motion**      | Prefer **forward when linear is significant**; turn only when linear≈0. This ended “spin until perfectly aligned” jitter. Yaw Nav2 tolerances alone did **not** fix it.                 |
| **Nav2 bringup**         | Custom `navigation_sim.launch.py` **omits collision_monitor**; `cmd_vel_smoothed`→`/cmd_vel`. Empty `observation_sources: []` crashed Jazzy; `enabled: False` still died on configure.  |
| **Dashboard**            | Grid Map = occupancy only (`grid_img`); Nav Plan = plans + frontiers + scores (`nav_plan_img`); Depth Debug; Current Frontier (VLM) with overlay.                                       |
| **Map realism**          | Publish-time `obstacle_inflation_m=0.10` on `/grid_map` so frontiers + Nav2 share thickened walls.                                                                                      |
| **Msgs**                 | `RateFrontierOpenness` / `FrontierOpennessScores` carry `reasonings`.                                                                                                                   |




### What did *not* work (do not re-try blindly)

- Clipping near `range_max` as “free” to hide far walls — erases real walls.
- Empty collision_monitor `observation_sources: []` — invalid param crash.
- Disabling collision sources only — node still aborted lifecycle bringup.
- Raising `rotate_to_heading_min_angle` / `yaw_goal_tolerance` (±30°→±60°) — **did not** stop path jitter; root cause was cmd_vel angular-first priority.
- Publishing `/odom` on the TF keepalive timer — filled exact-stamp cache (2048) and deferred all scans.
- `setup.py` console_scripts alone for `current_frontier_view_node` — ament_cmake needs `install(PROGRAMS)`; missing exe killed tmux on launch.



### Incidental / still noisy

- `known_pose_mapper: No /odom with exact scan stamp` still appears under load (secondary while navigating).
- Costmap “timestamp earlier than transform cache” for `base_link` still logs; motion works around it for now.
- VLM openness scores cluster high (see backlog #4).



### Next session backlog (priority)

1. **~1 m goal acceptance circle** — With drive-first discrete steps, the robot sometimes orbits the target instead of finishing. Treat “within ~1 m of goal” as arrived and release to the next frontier/scan.
2. **DFS child order toggle (project action)** — Button to pick highest-openness-first vs lowest-first when selecting the next child. **Default: highest first** (want to measure that policy).
3. **Unknown = lethal for planning** — Planner must not path through unknown cells (treat like occupied). Stops “jailbreak” routes that leave the known room and cut through unexplored space behind walls. Likely Nav2 `allow_unknown: false` + costmap/lethal unknown handling; verify frontiers still detect free/unknown boundaries.
4. **Long-term: VLM openness calibration** — Model is consistently optimistic (mostly 3–4). Need a wider score mix (1–4). Investigate prompt, examples, temperature, or a post-score prior — after motion/planning path is solid.



### Ops reminder

Stop Episode → Run after bridge/Nav2/explore/VLM changes. Reconnect Elytra if `project.yaml` views change. C++ needs in-container `colcon build`; Python under bind mounts is live with symlink-install.

---



## 2026-07-21 — collision_monitor aborts Nav2 bringup again



### Logs

`Failed to change state for node: collision_monitor. Exception: change_state service is not available!` → `Aborting bringup.`

### Cause

Even with sources `enabled: False`, collision_monitor still dies/hangs during
configure; lifecycle manager then aborts the whole Nav2 stack.

### Fix

Custom `navigation_sim.launch.py`: omit collision_monitor; remap
`cmd_vel_smoothed` → `cmd_vel`. `nav2_exploration.launch.py` uses it instead of
stock `nav2_bringup/navigation_launch.py`.

### Ops

Stop → Run.

---



## 2026-07-21 — Path jitter: angular-first discrete bridge



### Symptom

Yaw Nav2 tolerances (±30°/±60°) did not stop jitter. Robot only stepped
forward when almost perfectly aligned with the blue path.

### Cause

`cmd_vel_to_intent` checked **angular before linear**. RPP emits
`linear>0` + mild `angular` while following; every tick became a 10° turn
until angular dropped below threshold.

### Fix

Prefer drive when `|linear| > linear_threshold`; turn only when linear is
below threshold (true rotate-in-place).

### Ops

Stop → Run (Python bind-mounted / symlink).

---



## 2026-07-21 — tmux dies after start (missing current_frontier_view_node)



### Symptom

Episode tmux exits a few seconds after Run.

### Cause

`current_frontier_view_node` was only in `setup.py` console_scripts.
`explorer_mission` installs Python nodes via **CMake** `install(PROGRAMS)` —
launch could not find the executable → `ros2 launch` aborted → trap killed tmux.

### Fix

Add `install(PROGRAMS ... RENAME current_frontier_view_node)` to CMakeLists.txt.
Guard test: `test_launch_executables.py`.

### Ops

Stop → Run (start_sim rebuilds packages).

---



## 2026-07-21 — Dashboard views, yaw slack, wall inflate, VLM frontier panel



### Changes

1. **Grid Map vs Nav Plan:** `map_renderer/grid_img` (occupancy only) vs
  `map_renderer/nav_plan_img` (plans + frontiers + scores). `project.yaml` updated.
2. **Yaw ±30°:** `yaw_goal_tolerance` + `rotate_to_heading_min_angle` = 0.524 rad.
3. **10 cm wall inflate:** `obstacle_inflation_m=0.10` at mapper publish time
  (`inflate_occupied`) so frontiers + Nav2 share thickened walls.
4. **Current Frontier view:** scores carry `reasonings`;
  `current_frontier_view_node` publishes annotated JPEG on
   `/exploration/debug/current_frontier_img`.



### Ops

Rebuild msgs + mission in container, then Stop → Run (reconnect so views JSON
picks up new panels).

---



## 2026-07-21 — Blue path, robot frozen, "Passing new path" spam



### Symptoms

Nav2 draws blue path; robot does not move; `controller_server` repeats
`Passing new path to controller`; costmap TF "earlier than transform cache"
noise; mapper exact-stamp deferred.

### Cause

Live `/cmd_vel` was `angular.z=0.1` (RPP aligning). `cmd_vel_to_discrete`
`angular_threshold=0.15` dropped it → **no DiscreteMove** → no Habitat step.
Controller keeps re-feeding the same path.

### Fix

- Default angular threshold `0.15` → `0.05` (accept 0.1 rad/s turns)
- RPP `rotate_to_heading_min_angle` `0.785` → `0.2` (use full 0.4 rad/s sooner)



### Ops

Stop Episode → Run. Expect DiscreteMove / motion while path is active.

---



## 2026-07-21 — collision_monitor empty params crash (Nav2 stuck)



### Logs

- `InvalidParameterValueException: observation_sources: No parameter value set`
- `collision_monitor` died (exit -6)
- lifecycle_manager forever: `Waiting for service collision_monitor/get_state...`
- explore: `navigate_to_pose action server not available` → exit 1



### Cause

Disabling sources with `observation_sources: []` / `polygons: []` is **invalid** in Nav2 Jazzy — parameter must be set to named entries.

### Fix

Keep `observation_sources: ["scan"]` + `polygons: ["FootprintApproach"]` with `enabled: False` on both. Node stays up; no stop-on-invalid-source.

### Ops

Stop Episode → Run (params are bind-mounted / relaunched with episode).

---



## 2026-07-21 — Collision-monitor stops + mapper stamp cache flood



### Logs

- collision_monitor: TF future by ~10 ms → "Robot to stop due to invalid source" → Nav2 stuck timeout
- known_pose_mapper: exact-stamp miss with cache=2048 (full)



### Cause

TF keepalive published **/odom** every tick → flooded mapper cache and evicted scan-matched stamps. Collision monitor also aborted on tiny TF lag during discrete moves.

### Fix

- 30 Hz **TF-only** keepalive (no `/odom`)
- Disable collision sources via `enabled: False` (not empty lists — see entry above)



### Ops

Stop → Run.

---



## 2026-07-21 — VLM abort on truncated JSON (45 frontiers)



### What the logs showed

1. Frontiers OK: `kept=45`.
2. Costmap TF drops (`timestamp earlier than transform cache`) + mapper exact-stamp deferred — noisy but secondary.
3. **Hard fail:** Ollama `num_predict=64` truncated JSON mid-`reasoning` before `"score"`. Parser found no int → action aborted → `VLM rating failed with code 6`.



### Fix

- Prompt: emit `"score"` first; short reasoning.
- `num_predict` 64 → 192.
- Parser: regex `"score": N` on truncated JSON.
- Per-frontier catch → default score 2 (do not abort whole batch).



### Ops

Stop → Run (reload vlm_node).

---



## 2026-07-21 — TF keepalive + frontier radii split + openness labels



### TF / Nav2 stamp spam

- Cause: DiscreteMove suppressed all timer publishes → stale `odom→base_link` → future extrapolation.
- Fix: during motion, publish lightweight `get_pose` TF/odom keepalive (no depth); costmap `transform_tolerance: 1.0`.



### Frontiers empty after 360°

- Cause: same `frontier_detection_radius=5` used for **exclusion** around root → wiped ~4 m frontier ring.
- Fix: `frontier_exclusion_radius=1.0` (dedupe only); `frontier_detection_radius=50.0` (keep far frontiers). `radius<=0` now means unlimited keep.



### Nav-plan openness labels

- Map renderer draws 0–5 above each rated tree node (larger, above the dot).



### Ops

Stop → Run (rebuild already done with symlink; explore_node needs reload).

---



## 2026-07-21 — Mapping cleanup: upper_third is the fix



### Root cause (confirmed)

Low Habitat camera (~0.1 m) + **center** scan band → intermittent **floor** hits → phantom linear walls on `/grid_map`.

### Final solution

`band_anchor: upper_third` (24 px at ~H/3). Documented in `design_doc.md`.

### Cleanup (removed non-solutions)

- Legacy `free_near_eps` blunt clip path (July distance-band “fix”)
- `free_near_max_eps` ROS param (horizon eps is internal to `integrate_scan`)
- Dead helpers (`column_ranges_from_depth`, band slice aliases)
- Bloated characterization tests for the blunt clip



### Kept

- `depth.far=50` + sat→NaN (separate far-wall/void hygiene)
- Depth Debug dashboard view
- Focused upper_third / floor-phantom regression tests



### Verified

pytest: scan_from_depth, scan_to_occupancy, long_range_mapping, depth_debug_viz, depth_scan_range.

---



## 2026-07-21 — Scan band → upper third



### Theory

Phantom ~3 m walls may come from mid-image depth (furniture / clutter) because laserscan used the **center** 24-row band.

### Change

- New `band_anchor: upper_third` — 24-px band centered at row `H/3` (480 → rows 148–172).
- Default in launch + node.
- Projection docs/trig: Habitat Z-depth pinhole; elevation via `pixel_elevation_rad`; 2-D range still `hypot(Z, -x_cam)` using the actual band row.



### Verified

`test_scan_from_depth` / long-range / `test_depth_scan_range` — upper_third sees high wall, ignores mid 3 m phantom.

### Ops

Stop → Run (reloads depth_to_laserscan).

---



## 2026-07-21 — Depth Debug dashboard view



### Change

Added **Depth Debug** panel (`/depth_data` → colorized JPEG) so we can see whether grid hallucinations originate in the depth image.

Legend: magenta=NaN/inf, red=0, dark red=`<range_min`, turbo=`0.1–10 m`, yellow=`>10 m` below sat, white=sat~`sensor_far`, orange=negative.

### Files

- `sim/scripts/depth_debug_viz.py` + `test_depth_debug_viz.py` (11 passed)
- `elytra_view_server.py` handles `32FC1`; `start_sim.sh` runs bind-mounted script
- `project.yaml` view `depth-debug`



### Ops

Reconnect project in Elytra (rewrites views JSON) → Stop → Run Episode.

---



## 2026-07-21 — Saturation ≠ free: sensor_far classifier



### Problem

July `free_near_eps=2.5` treated anything within 2.5 m of `range_max` as free. Habitat saturated voids and real ~8 m walls share that band → false free arcs; distance thresholding alone cannot separate them.

### Fix

1. Habitat `depth.far` **10 → 50 m** so room-scale walls get true depth; only true voids saturate near 50.
2. `normalize_range`: near `sensor_far` → **NaN** (UNKNOWN, skip ray); past mapping `range_max` but below far → clear to horizon; honest hits kept.
3. Mapper `free_near_max_eps` default **2.5 → 0.05** (horizon clear only).
4. Launch: `sensor_far=50`, `sat_eps=0.5`; drop active `free_near_eps` (legacy still available if set ≥0).



### Tests

`test_long_range_mapping.py` + scan_from_depth + scan_to_occupancy → **53 passed** (prior xfails now green).

### Ops

**Stop Episode → Run** (engine reload required for `depth.far`).

### What we did *not* do

Did not keep widening the blunt free band. Mid-range ~3 m linear walls still need live diagnosis if depth itself emits a constant plane.

---



## 2026-07-21 — Long-range mapping test harness (no pipeline fix yet)



### Symptom (live)

Grid still hallucinates (1) a wide free arc where a wall exists, and (2) an occasional linear occupied wall ~3 m ahead. July `free_near_eps=2.5` clip did not solve this reliably.

### Work

- Documented depth → `/scan` → `/grid_map` pipeline for debugging.
- Added controlled synthetic suite: `explorer_bridge/test/long_range_scenes.py` + `test_long_range_mapping.py`.
- Suite encodes both failure modes, characterizes the clip-band false-free-arc, and leaves **2 strict xfail** targets for a real fix (8 m wall occupied under default eps; saturated open must not claim free-to-horizon).



### Verified

`pytest src/explorer_bridge/test/test_long_range_mapping.py` → **15 passed, 2 xfailed**.

### Insight (for next fix)

Habitat saturated open space and a real wall at ~8 m share the same finite depth value. `normalize_range` / `free_near_eps` cannot distinguish them — need a better classifier than a distance band.

---



## 2026-07-17 — Day summary (mapping + teleop + session hygiene)

Long debugging day on Habitat grid mapping and Elytra control. End state: known-pose occupancy mapper (no slam_toolbox), cleaner scan integration, Stop Episode that actually kills orphans, and fast teleop buttons via unix socket.

### Themes

1. **Pose / map sync** — Spiral FOV, yaw lag while rotating, then the opposite (no scans during 360°) from TF “future” extrapolation on a blocked executor.
2. **Scan quality** — Fake max-range walls, stacked arcs on step/rotate, map-wide free triangle on rescale.
3. **Ops / UX** — Duplicate robot sessions after Stop; slow move buttons (ROS oneshot → socket teleop).



### Architecture decisions that stuck

- **No slam_toolbox** for sim: Habitat GT pose is privileged; `known_pose_mapper` raycasts `/scan` into `/grid_map` with `map`≡`odom`.
- Habitat→ROS pose: `x=-hab_z`, `y=-hab_x`, `yaw=atan2(-fwd.x, -fwd.z)` so turn_left → +yaw and forward → +x.
- Exact `/odom`↔`/scan` stamp match (`max_stamp_skew_sec: 0`); integrate from odom stamp cache, not blocking TF lookup.
- Saturated depth near `range_max` is free (`free_near_eps` / `free_near_max_eps` = **2.5 m**); free rays overwrite prior occupied.
- Expand grid for all ray endpoints **before** Bresenham (fixes corner free-triangle on rescale).
- Episode cleanup: `cleanup_episode.sh` + `stopScriptPath`; teleop: bridge `/tmp/elytra_teleop.sock` + Elytra `kind: teleop`.



### What did *not* work (or only partly)

- Silent “latest TF” fallback hid stamp skew by painting at wrong yaw.
- Exact stamp match alone did not stop smear until atomic `get_obs_and_pose` + DiscreteMove timer suppress + stronger signature guard.
- `free_near_eps=0.5` then `1.5` still left far arcs; **2.5 m** is the current default (far walls inside the clip band can look soft).
- Teleop still pays one `docker exec` per click on Windows — much faster than ROS CLI, not yet “instant.”



### Repos touched

- `new_vlm_exploration` (habitat mapper/bridge/scripts + this journal)
- `elytra-bridge` (stopScriptPath, teleopStep, UI allows teleop while inFlight)



### Ops reminder

Restart Elytra backend; Stop Episode → Run; reconnect project so `kind: teleop` buttons load.

Detail sections below are chronological notes from the same day.

---



## 2026-07-17 — Map-wide free triangle + faster teleop



### Symptom

1. Occasional huge white triangle into the map corner after rescale
2. Remaining far-range occupied arcs on rotate
3. Move buttons still very slow



### Cause

1. `integrate_scan` called `ensure_contains` (expand) mid-loop but kept a **stale** robot cell for Bresenham → diagonal free ray across the new grid
2. Clip band still too tight (8–9.5 m hits); `free_near_eps` → **2.5 m**
3. Teleop still went through oneshot script + `persistSessionState` + `bash -lc`



### Fix

- Pre-expand all ray endpoints, then raycast with stable origin
- Stronger clip margin (2.5 m)
- `kind: teleop` → `simTarget.teleopStep()` direct `docker exec python` to unix socket (no ROS CLI, no session persist)



### Ops

Restart Elytra backend + Stop/Run episode; reconnect project for button kinds.

---



## 2026-07-17 — Stacked max-range arcs + slow teleop



### Symptom

Each Step Forward painted a new occupied arc near sensor range; buttons were slow (full `ros2 action` oneshot).

### Cause

Live scans had many rays at 9.0–9.5 m while `free_near_eps` was only 0.5 m (freed ≥9.5). Free rays also did not clear prior occupied cells, so fake walls persisted.

### Fix

- `free_near_eps` / `free_near_max_eps` → **1.5 m**; free rays overwrite occupied
- Fast teleop: bridge unix socket `/tmp/elytra_teleop.sock` + `teleop_step.sh` (no ROS CLI)



### Ops

Stop → Run; reconnect project for button script paths.

---



## 2026-07-17 — Manual teleop project actions



### Change

Added Elytra project buttons: Step Forward / Rotate Left / Rotate Right / Step Backward via oneshot `discrete_move.sh` → `/movement/discrete_move`.

### Ops

Reload/reconnect the habitat3-exploration project in Elytra so `project.yaml` buttons refresh. Episode must be running.

---



## 2026-07-17 — Fake walls at ~depth clip



### Symptom

Grid showed obstacle rings ~5 m out where open space / far walls should be free.

### Cause

Saturated Habitat depth returns a finite near-max value; mapper treated it as a real hit.

### Fix

- `normalize_range` / `integrate_scan`: values within `free_near_eps` (0.5 m) of `range_max` clear free only
- Habitat depth `near=0.1`, `far=10.0` to match laserscan `range_max`



### Ops

Stop → Run (engine reload required for max_depth).

---



## 2026-07-17 — Smear persists despite exact stamp match



### Symptom

FOV still smeared across yaw during bootstrap; mapper logged `No /odom with exact scan stamp` while cache was full.

### Root causes

1. Separate IPC `get_obs` + `get_pose` can disagree; timer also republished between turns with new stamps
2. Pending scans dropped after 1s even when matching odom still existed; cache only 256
3. Spiral guard treated tiny range noise as a “new” FOV and allowed re-integrate at new yaw



### Fix

- Engine `get_obs_and_pose` (atomic); bridge uses it; suppress timer publishes while DiscreteMove active
- Mapper: OrderedDict stamp cache (2048), pending only drops when stamp older than oldest cached odom
- Stronger `signatures_similar` smear guard



### Ops

**Stop Episode → Run** (reloads engine + bridge + mapper).

---



## 2026-07-17 — Exact odom/scan stamp match (no skew)



### Symptom

One laser FOV smeared across several yaw angles during the bootstrap spin.

### Fix

`find_pose_for_stamp` default and mapper `max_stamp_skew_sec` are **0** — only integrate when `/odom` and `/scan` share an identical stamp. Pending scans still wait for the matching odom.

### Verified

`test_find_pose_default_rejects_near_miss_negative` + exact-match positive.

---



## 2026-07-17 — Mapper skipped all scans (TF “future” extrapolation)



### Symptom

After rejecting stale-TF fallback, robot completed full 360° bootstrap with `/grid_map` only showing the original forward wedge. Logs: `Lookup would require extrapolation into the future` — scan stamp ~3–5s ahead of latest TF.

### Root cause

`known_pose_mapper` called `lookup_transform(..., timeout=0.25)` inside the scan callback on a **single-threaded** spin. That blocked the executor so `TransformListener` could not ingest `/tf`, TF never caught the scan stamp, and every integrate was skipped. (Previously the silent “latest TF” fallback hid this by painting at wrong yaw.)

### Fix

- Mapper integrates via **/odom stamp cache** (map≡odom), not blocking TF lookup; pending scans drain when matching odom arrives
- Bridge JPEG writes moved to a background thread so they cannot stall odom/depth publish



### Verified

Unit tests for `find_pose_for_stamp` + existing sync suite.

### Ops

**Stop Episode → Run** to reload mapper + bridge.

---



## 2026-07-17 — Grid map yaw lag (~3s) while rotating



### Symptom

During Habitat rotation, `/grid_map` kept painting the depth FOV at the old (≈0°) heading for a few seconds; TF/robot marker then caught up and the map was already corrupted.

### Root cause

1. Bridge published **depth before odom/TF**, and JPEG writes on the bind mount delayed TF further.
2. `known_pose_mapper` looked up TF at the scan stamp, then on failure **silently used latest TF** (stale yaw) → current FOV at wrong heading.



### Fix

- Publish odom/TF first, then RGB/depth/birdseye; JPEG last
- Mapper: skip integrate when stamp TF lookup fails (no latest fallback)
- Grid publish_hz 2 → 5 Hz



### Verified

`test_scan_to_occupancy.py` + `test_depth_camera_info_sync.py` (14 passed), including stamp-TF-before-depth and no-stale-fallback controls.

### Ops

**Stop Episode** then **Run** so bridge + mapper reload.

---



## 2026-07-17 — Conflicting duplicate robot sessions



### Symptom

Multiple Habitat/ROS stacks ran at once (duplicate `depth_to_laserscan`, `known_pose_mapper`, map→odom TF, etc.), so Stop Episode left processes alive and the next Run stacked on orphans.

### Root cause

Elytra `simTarget.stop()` only sent Ctrl-C and `tmux kill-session`. Orphans from `docker exec -d ros2 run …` (debug hot-swaps) and incomplete prior stops lived outside tmux. `start_sim.sh` only partially cleaned before launch.

### Fix

- `sim/scripts/cleanup_episode.sh` — soft then hard `pkill` of engine/viewer/ROS mission patterns + IPC socket
- `stop_sim.sh` — Ctrl-C/kill tmux, then full cleanup (`CLEANUP_KILL_TMUX=1`)
- `start_sim.sh` — cleanup before every launch
- `project.yaml` `sim.stopScriptPath` → `/workspace/scripts/stop_sim.sh`
- Elytra: load `stopScriptPath`; `simTarget`/`sshTarget` `.stop()` prefer that script



### Verified

- Elytra: `stopScriptPath.test.js` (22 suite tests green)
- Container: `test_cleanup_episode.py` (5 passed); after `stop_sim.sh`, no leftover mapper/scan/engine procs



### Ops

**Stop Episode** then **Run Exploration Episode** for a single clean stack.

---



## 2026-07-17 — Spiral grid map: Habitat yaw/axes vs ROS



### Symptom

Robot looked stationary (or wrongly oriented) while `/grid_map` painted the depth wedge in a spiral around the robot.

### Root cause

`habitat_engine.get_pose()` used Habitat X/Z directly and `atan2(forward.x, -forward.z)`. That made:

- ROS +X ≠ agent forward (agent looks −Z at spawn)
- `turn_left` decrease reported yaw (CW in ROS) while depth stayed body-forward

Known-pose mapper then integrated correct body-frame scans at the wrong world headings → spiral copies of the FOV.

Secondary: bridge timer vs move callback could pair stale depth with fresh yaw (lock added).

### Fix

- ROS pose: `x=-hab_z`, `y=-hab_x`, `yaw=atan2(-fwd.x, -fwd.z)` so turn_left → +yaw and forward → +x
- Bridge `_io_lock` around step + depth/odom publish
- Mapper skips identical scan content when yaw jumps (spiral guard)



### Verified

- Unit: `test_habitat_ros_pose.py`, `test_scan_to_occupancy.py` spiral guards
- IPC after engine reload: turn_left → positive Δyaw



### Ops

**Re-run the exploration episode** (engine must reload `get_pose`; kill orphan hot-swapped scan/mapper nodes). Do not keep the broken session.

---



### Decision

Match real robot (T265 pose + depth/scan mapping): **no slam_toolbox**. Pose is privileged (Habitat GT / T265); `/grid_map` is built by raycasting `/scan` into an occupancy grid using map→base TF.

### Changes

- `known_pose_mapper_node` + `scan_to_occupancy.py` (Bresenham integrate)
- Launch: static `map`→`odom` identity; remove slam_toolbox lifecycle
- Depth scan pipeline kept (center band, FOV-only, NaN uncovered, range 10 m)
- Design doc + explore_node wait messages updated



### Verified

- Unit: `test_scan_to_occupancy.py` (rotate-in-place accumulates bearings)
- Live hot-swap: slam absent; after 360° known cells **9.8k → 57k**



### Ops

Re-run exploration episode for a clean stack (launch no longer starts slam).

---



### Symptom

Grid only showed a thin forward wedge; did not grow during the bootstrap 360°; looked like bad laser ranges.

### Root cause chain


| #   | Bug                                                                                                                  | Effect                                                     |
| --- | -------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------- |
| 1   | `band_anchor: bottom` on 0.1 m camera                                                                                | Floor (~0.26 m) published as obstacles                     |
| 2   | Uncovered 360° bins filled with `clear_range`                                                                        | Every scan ≈ identical free circle → bad SLAM matching     |
| 3   | Jazzy `slam_toolbox` `shouldProcessScan` drops **pure rotation** unless `check_min_dist_and_heading_precisely: true` | Map frozen during in-place 360° (translation still worked) |




### Fix

- Scan: `band_anchor: center`, uncovered bins → **NaN**, `range_max: 10`, FOV-only (`full_360: false`)
- SLAM: `check_min_dist_and_heading_precisely: true`, `use_scan_matching: false`, `max_laser_range: 10`, loop closing off for bootstrap
- Nav2 obstacle/raytrace ranges → 10 m
- Tests: scan NaN/FOV, `test_slam_spin_params.py`



### Verified (live)

```
before 360: known≈8397
after  360: known≈41389  (free 8k→39k, occ 214→2150)
```



### Ops

Re-run exploration episode so launch picks up YAML + scan node defaults. Hot `ros2 param set` alone does **not** fix #3 (thresholds cached in process).

### Did not work

- Assuming ranges were NaN/zero from the UI
- Disabling scan matching alone without the precise heading flag
- Runtime-only travel threshold changes without restarting slam_toolbox

---



## 2026-07-17 — Grid map empty: floor band mistaken for laser hits



### Symptom

Episode spun 360°, explore exited in ~4s, grid map stayed almost all unknown (`-1`). UI looked like laser ranges were 0/NaN.

### What it actually was

`/scan` was finite and non-zero, but **wrong**: `band_anchor: bottom` on a level camera at 0.1 m made the bottom 24 depth rows the **floor** (~0.26–0.36 m). Those near hits were published as obstacles; center rows had real walls (~4–5 m). SLAM built a tiny poisoned map (~25 free / 11 occ).


| Band         | Hits | Ranges                        |
| ------------ | ---- | ----------------------------- |
| bottom (bug) | 91   | 0.26–0.36 m (floor)           |
| center (fix) | 38   | 4.2–5.0 m (walls), 0 floorish |


TF/`/odom` were fine (`map→odom→base_link` present). July-4 verification that celebrated `min≈0.26 m, 91 hits` was this floor artifact.

### Fix

- Default `band_anchor` → `center` in `nav2_exploration.launch.py` + `depth_to_laserscan_node.py`
- Regression tests: `test_scan_from_depth.py` (Habitat-like floor vs wall), `test_depth_scan_range.py`



### Verified

- Unit: 9/9 `test_scan_from_depth.py`; sim script tests pass
- Live hot-restart with `band=center`: `floorish(<0.5)=0`, wall hits ~4.2 m; after slam reset + motion, free cells grew (183→315) and occ appeared



### Ops

Re-run exploration episode so launch picks up `center` (hot param set alone does not reload cached node state). Optional: `/slam_toolbox/reset` if an old bottom-band map is still loaded.

### Did not work

- Assuming NaN/zero ranges from the UI alone — always sample `/scan` + depth row bands first.

---



## 2026-07-04 — SLAM bootstrap + 360° depth scan fixes (episode runs end-to-end)



### Symptom

Episode started but laser scan looked broken: ~90° wedges, zero/invalid ranges, unknown patches adjacent to the robot, and the grid map did not update during the initial 360° rotation.

### Root cause chain


| #   | Bug                                                                    | Effect                                        |
| --- | ---------------------------------------------------------------------- | --------------------------------------------- |
| 1   | `depthimage_to_laserscan` **TRANSIENT_LOCAL** QoS vs slam **VOLATILE** | slam never subscribed → no `map` TF           |
| 2   | `range_max: 3.5` vs Habitat center depth **4–16 m**                    | all-NaN `/scan`                               |
| 3   | Jazzy `async_slam_toolbox_node` not lifecycle-activated                | slam ran but ignored `/scan`                  |
| 4   | Depth camera at **1.5 m** (horizon band)                               | sparse/invalid floor returns                  |
| 5   | Scan in `depth_frame`, ~90° FOV only                                   | blind sectors → unknown wedges near robot     |
| 6   | Odom updated on turn but depth republished on timer only               | pose/scan timestamp mismatch during 360° spin |




### Fixes

- **Custom scan pipeline**: `depth_to_laserscan_node.py`, `scan_from_depth.py` — SensorDataQoS, floor band (bottom 24 rows), **360-bin** scan in `base_link`, **5 m clear_range** (invalid/>5 m → 5.0, never 0/`inf`).
- **Camera**: Habitat sensors + static TF → **0.1 m** height, level mount.
- **SLAM / Nav2**: `LifecycleNode` configure/activate for slam_toolbox; Nav2 delayed 20 s; `max_laser_range: 5.0`.
- **Bridge sync**: `_publish_sensor_data()` after each discrete move step (depth + odom same stamp).
- **Episode startup**: `start_sim.sh` colcon build; full Nav2 Jazzy params; VLM client wait (no throw); explore_node SLAM bootstrap + 90 s readiness wait.
- **Tests**: `test_scan_from_depth.py`, `test_depth_camera_info_sync.py`, `test_depth_scan_range.py`, `verify_exploration_stack.py`.



### Verified (container e2e)

```
STACK_OK scan_finite=1440/1440 grid=True map_tf=True   # 360 bins, all finite
scan: base_link, min≈0.26 m, max=5.0 m, 91 bins with real hits
All dependencies are ready → Exploration started → Exploration completed (exit 0)
Managed nodes are active (Nav2)
13 unit tests pass (positive + negative + harness)
0 [ERROR] lines in episode log
```



### Ops

- **Restart episode** after pull so Habitat reloads 0.1 m camera (`docker compose restart sim` if stale zombies).
- **Rebuild image** for persistence: `cd habitat3-exploration/sim/docker && docker compose build`.
- **Ollama**: `ollama pull qwen3-vl:4b-instruct` on host (`host.docker.internal:11434`).

---



## 2026-07-03 — Elytra episode dies immediately after “Run Exploration Episode”



### Symptom

Press **Run Exploration Episode** → Habitat engine starts (SSD warning + socket line), ROS launch prints two `[launch]` lines, then Elytra session ends with no further output.

### Root causes (stacked)


| Failure                                                                    | Effect                                                                                                                        |
| -------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| `depth_camera_info_node` / bridge executables missing in container install | `ros2 launch` failed early (`executable not found`) → `start_sim.sh` exits                                                    |
| Incomplete `nav2_params.yaml` for Nav2 Jazzy                               | `collision_monitor`: missing `observation_sources`; `docking_server`: missing `dock_plugins` → lifecycle manager aborted Nav2 |
| `frontier_vlm_client_node` threw if VLM action server slow                 | Process SIGABRT on startup                                                                                                    |
| Missing `pyyaml` on system Python                                          | `vlm_node` / `maprender_node` exit immediately                                                                                |
| No `colcon build` before launch in `start_sim.sh`                          | Bind-mounted source changes not installed                                                                                     |


The **SemanticScene SSD warning** (`skokloster-castle.scn`) is benign — engine still listens on `/tmp/habitat_engine.sock`.

### Fixes

- `start_sim.sh`: `colcon build --packages-select explorer_msgs explorer_bridge explorer_mission` before launch.
- `config/nav2_params.yaml`: added `smoother_server`, `route_server`, `velocity_smoother`, `collision_monitor`, `docking_server` sections (match Nav2 Jazzy defaults).
- `frontier_vlm_client_node.cpp`: wait up to 120s for VLM server; drop batches instead of throwing.
- `explore_node.cpp`: Nav2 action wait extended to 90s.
- `Dockerfile`: `pip install pyyaml` for ROS Python nodes.



### Verified

- `bash /workspace/scripts/start_sim.sh` in `habitat3-sim` now passes launch header, starts all nodes, reaches `Exploration started` (session stays alive).
- Expect TF/`/grid_map` warnings for ~15–20s while slam_toolbox initializes; not a crash.



### Ops

- **Running container (no rebuild):** `docker exec habitat3-sim pip3 install --break-system-packages pyyaml` once if `vlm_node` dies with `No module named 'yaml'`.
- **Fresh container:** `docker compose build` from `habitat3-exploration/sim/docker` picks up Dockerfile + params.
- **Ollama:** host must run `ollama pull qwen3-vl:4b-instruct` (container uses `host.docker.internal:11434`).

---



## 2026-07-03 — Nav2 + SLAM sim-to-real mapping, frontier decision tree restructure



### Goals

1. Replace privileged Habitat pathfinder map with **sensor-driven SLAM** (`depth → /scan → slam_toolbox → /grid_map`) and **Nav2** obstacle-aware navigation (port of ROS 1 `move_base` stack).
2. Replace continuous frontier filtering + VLM frontier **selection** + graph/Dijkstra backtrack with a **global frontier decision tree**: on-demand OpenCV detection at leaf nodes, parallel VLM **openness** ratings (0–5), DFS that prefers **lowest** score first, in-place termination when the tree is exhausted.



### What we built

**Nav2 + SLAM pipeline**

- Default launch: `nav2_exploration.launch.py` (includes `exploration.launch.py` + Nav2 + slam_toolbox + depthimage_to_laserscan).
- `explorer_bridge`: `odom → base_link` TF (SLAM publishes `map → odom`); optional privileged `habitat_map_node` gated by `use_privileged_map:=false` default.
- `cmd_vel_to_discrete_node.py` — `/cmd_vel` → `/movement/discrete_move` (ROS 1 `cmd_vel_to_actions` port).
- `Nav2Navigator` + `explore_node` `navigation_mode:=nav2|discrete`.
- Docker: Nav2 + slam_toolbox packages; `config/nav2_params.yaml`, `config/slam_toolbox.yaml`.
- Elytra: real-time motion toggle, Nav2 plan overlay view (`nav-plan-map`).

**Frontier decision tree (replaces old frontier/graph stack)**

- `FrontierTree` **library** — `createRoot`, `addChild`, `selectNextChild` (lowest openness, random tie), `hasUnexploredNodesExcluding` (in-place termination), `markFullyExplored` (score 0 → explored immediately).
- `explore_node` **rewrite** — loop: rotate360 → detect at leaf only (exclusion mask around all tree nodes + radius filter) → parallel VLM rate → navigate lowest-score child or backtrack to parent.
- **Removed:** `frontiers_node`, `graph_node`, `graph_logic`, blacklist, `chosen_frontier`, `FrontierViewsProcess` / `vlm/query`.
- **VLM:** `vlm/rate_frontiers` (`RateFrontierOpenness` action); parallel Ollama HTTP per image; JSON `parse_openness_score()`; no grid map in prompt.
- **ROS topic contract (tiered):**
  - Tier 1: `exploration/frontier_tree`, `exploration/status` (latched)
  - Tier 2: `exploration/vlm/views`, `exploration/vlm/scores`
  - Tier 3 (optional): `exploration/debug/events`, `exploration/debug/last_vlm_batch` via `publish_debug_topics:=true`
- `maprender_node`**:** subscribes `/exploration/frontier_tree`; labels nodes with VLM score 0–5; dropped unused `map_img_raw`.

**New messages**

- `FrontierTree`, `FrontierTreeNode`, `FrontierOpennessScores`, `ExplorationStatus`, `RateFrontierOpenness.action`
- `FrontierViews.frontier_ids` is now `uint32[]` (tree node IDs)



### Problems & fixes


| Problem                                | Root cause                                                      | Fix                                                                    |
| -------------------------------------- | --------------------------------------------------------------- | ---------------------------------------------------------------------- |
| `selectNextChild` picked wrong child   | `addChild` held stale `parent*` after `vector` reallocation     | Re-`find(parent_id)` after `push_back`                                 |
| colcon build failed on `nav2_msgs`     | Missing `find_package(nav2_msgs)` + Nav2 not in container image | Added CMake deps; `apt install ros-jazzy-navigation2` in dev container |
| `Nav2Navigator` incomplete type errors | Forward-declared `NavigateToPose` in header                     | Full `#include <nav2_msgs/action/navigate_to_pose.hpp>`                |




### Verified

- **colcon test** `explorer_mission`: 24/24 gtests pass (frontier detection mask, frontier tree, harness).
- **pytest** `test_py/`: 31/31 pass (including `parse_openness_score`).
- **Elytra** backend: 18/18 Node tests pass.
- Container `colcon build --packages-select explorer_msgs explorer_mission` succeeds after Nav2 packages installed.



### Key files

- `explorer_mission/src/explore_node.cpp` — tree exploration loop
- `explorer_mission/src/frontier_tree.cpp`, `include/explorer_mission/frontier_tree.hpp`
- `explorer_mission/src/frontier_detection.cpp` — `buildExclusionMask`, `filterContoursNearRobot`
- `explorer_mission/explorer_mission/vlm/vlm_node.py` — parallel openness rating
- `explorer_mission/launch/nav2_exploration.launch.py`, `launch/exploration.launch.py`
- `explorer_bridge/cmd_vel_to_discrete_node.py`, `depth_camera_info_node.py`
- `ros_workspace/design_doc.md` — tiered ROS topic contract



### Ops notes

- Rebuild in container after pull: `colcon build --packages-select explorer_msgs explorer_mission`
- Launch episode via Elytra Connect → Run Exploration Episode (`start_sim.sh` uses `nav2_exploration.launch.py`).
- Debug: `ros2 topic echo /exploration/status`, `/exploration/frontier_tree`
- Params: `frontier_detection_radius` (default 5.0 m), `publish_debug_topics` (default false)

---



## 2026-07-01 — Local Ollama VLM, multi-panel sim views, frontier pipeline fixes



### Goal

Replace Gemini-only VLM with **local Ollama** (default) to avoid rate limits; add Elytra
multi-panel simulation dashboard; fix frontier detection/filtering/VLM index bugs so
exploration covers more of the map and VLM choices match map labels.

### What we built

**Local VLM backend (**`habitat3-exploration`**)**

- Pluggable `vlm/backends/`: `OllamaBackend` (default) + `GeminiBackend` (opt-in).
- Env: `VLM_BACKEND=local`, `VLM_OLLAMA_URL`, `VLM_LOCAL_MODEL`, `VLM_LOCAL_MAX_EDGE`, etc.
- Wired through `docker-compose.yml`, `sim/.env.example`, Elytra Settings `envFields`.
- `qwen3-vl:4b-instruct` on host Ollama (instruct variant — thinking model returns empty at low `num_predict`).
- `think: false` in Ollama `/api/chat`; image downscale before inference; warmup on startup.
- `sim/scripts/benchmark_vlm.py` for manual latency tuning.
- **21** VLM pytest tests (mocked HTTP).

**Elytra multi-panel simulation dashboard (**`elytra-bridge`**)**

- `project.yaml` `views:` contract — third-person (`/birdseye_data`), RGB (`/image_data`), grid map (`/map_renderer/map_img`).
- `SimulationDashboard.jsx` + `rosViewBridge.js` + `viewConfig.js`; proxy routes `/sim/views`, `/sim/views/:id/frame`.
- `scripts/ros-view-server/elytra_view_server.py` on port **8090** in container.
- Birdseye chase camera in `habitat_engine.py`; `/birdseye_data` in `explorer_bridge_node`.
- **14/14** `simViews.test.js` pass.

**Frontier + exploration fixes**

- Renumber filtered frontier IDs to **0..K-1** (map labels, VLM captions, validation aligned).
- Fix `maprender_node` contour drawing (pixel coords, not world).
- Widen filter: **0.5–15 m**, max **8** frontiers; compute raw frontier midpoints.
- VLM index validation against candidate count (not raw contour count) — fixes spurious choice of `4` when only 2 options.
- `validate_frontier_choice()` in `parsing.py`; skip VLM for single-frontier batches.
- Stronger explore fallback when filtered set empty; stop-reason logging.
- Maprender re-renders on frontier update; `maprender` rate 1 Hz.

**Earlier same session (carried in)**

- Gemini API key fail-fast (`gemini_auth.py`).
- Map image race: `frontier_vlm_client` pending retry + faster maprender.
- `frontier_vlm_client` map batch queue when map not ready yet.



### Problems & fixes


| Problem                             | Symptom                                  | Root cause                                                                | Fix that worked                                                   |
| ----------------------------------- | ---------------------------------------- | ------------------------------------------------------------------------- | ----------------------------------------------------------------- |
| Gemini rate limits                  | VLM failures mid-episode                 | Cloud quota                                                               | Local Ollama default; `VLM_BACKEND=gemini` fallback               |
| `qwen3-vl:4b` empty response        | VLM returns blank / explore fails        | Thinking model burns `num_predict` on internal reasoning                  | Use `qwen3-vl:4b-instruct`; `"think": false` in API               |
| Compose ignores `sim/.env`          | Container still had old `VLM_*` defaults | `${VAR}` resolved from compose cwd, not `env_file`                        | `docker compose --env-file ../.env up`                            |
| Frontier labels in white space      | Numbers not on boundary                  | Contour `points` are grid pixels; maprender used `world_to_flipped_pixel` | `grid_pixel_to_flipped_pixel()`                                   |
| VLM picks frontier 4 with 2 options | Wrong navigation target                  | Validation vs `raw_frontiers_size`, not filtered IDs                      | Validate `0..N-1`; lookup by array index                          |
| Few frontiers (count=1–2)           | Large gray areas unexplored              | 1–5 m filter, max 5, aggressive blacklist                                 | 0.5–15 m, max 8, raw fallback                                     |
| "Freeze" after ~3 steps             | Sim runs but no exploration              | `explore_node` exited cleanly; orphan VLM query still in flight           | Single-frontier: no VLM publish; fallback frontiers; stop logging |
| View server 404 on rgb/bird         | Panels empty                             | QoS mismatch on `sensor_msgs/Image`                                       | `qos_profile_sensor_data` in view server                          |
| No map at first VLM batch           | "No map image yet"                       | maprender 0.1 Hz + one-shot client                                        | 1 Hz maprender; pending batch retry                               |




### Verified end state

- Ollama **0.31.1** on Windows host; `qwen3-vl:4b-instruct` pulled; reachable from container (`host.docker.internal:11434`).
- VLM tests **21/21** pytest; explorer_mission gtests pass.
- Multi-panel proxies return HTTP 200 after connect + Run Episode.
- Exploration runs multiple VLM decision cycles with 2–3 frontiers (improved from count=1); still stops early if all candidates blacklisted — fallback logic added today.



### Key files

- `habitat3-exploration/ros_workspace/src/explorer_mission/explorer_mission/vlm/backends/` — Ollama + Gemini
- `habitat3-exploration/ros_workspace/src/explorer_mission/src/explore_node.cpp` — VLM index + fallback
- `habitat3-exploration/ros_workspace/src/explorer_mission/src/frontiers_node.cpp` — filter params + renumber
- `habitat3-exploration/ros_workspace/src/explorer_mission/explorer_mission/maprender_node.py` — contour fix
- `habitat3-exploration/sim/.env.example` — Ollama setup
- `elytra-bridge/application/frontend/src/SimulationDashboard.jsx`
- `elytra-bridge/application/backend/src/rosViewBridge.js`
- `elytra-bridge/scripts/ros-view-server/elytra_view_server.py`



### Ops notes

- **Ollama setup:** install on Windows, `ollama pull qwen3-vl:4b-instruct`, keep running before episodes.
- **Compose env:** `cd sim/docker && docker compose --env-file ../.env up -d sim`
- **Rebuild C++ after changes:** `colcon build --packages-select explorer_mission` in container (or rebuild image for Shutdown persistence).



### Still open

- Exploration may still terminate when all nearby frontiers are blacklisted despite large unknown regions — monitor `Stopping exploration: raw_frontiers=…` log; if `raw_frontiers=0`, trace `habitat_map_node` / incremental reveal.
- VLM latency ~3–12 s per multi-image query on laptop GPU — tune `VLM_LOCAL_MAX_EDGE` (384) or use `benchmark_vlm.py`.
- Birdseye / third-person panel depends on habitat engine chase camera — verify orientation per scene.

---



## 2026-06-25 — Exploration episode E2E: blank screen, zero frontiers, 120 s delay



### Goal

Get **Run Exploration Episode** working end-to-end in Elytra: noVNC shows the
scene, frontier detection finds valid targets in skokloster-castle, and the
explore loop proceeds in seconds (not minutes).

### What we fixed

- **Launch crash → blank noVNC**: `exploration.launch.py` referenced
`maprender_node` and `vlm_node`, but hybrid `ament_cmake` +
`ament_cmake_python` never installed Python `console_scripts`. Added
`install(PROGRAMS … RENAME …)` in `CMakeLists.txt`; shebang on `vlm_node.py`.
- **Habitat IPC**: `get_pose` failed on numpy-quaternion → explicit
`mn.Quaternion(Vector3(xyz), w)`; `get_map` needed `height` arg for
`get_topdown_view(mpp, height)`.
- **Incremental explored map**: new `explored_map.py` — navmesh flood-fill from
agent (4 m sensor range) reveals FREE/OCCUPIED; unobserved cells stay
UNKNOWN(-1). Wired into `habitat_engine.get_map()`.
- **~120 s action timeout**: `explore_node` blocked on action/service futures
without spinning → every `wait_for(120s)` hit full timeout. Background
`MultiThreadedExecutor` + thread-safe frontier state.
- `frontier_vlm_client_node` **crash**: nested `spin_some` inside callback while
`main()` already spins → FATAL "already added to executor". Made
`viewsCb` event-driven; timeout via wall timer.
- `vlm_node` **logger**: rclpy rejects printf-style `info("…%s", x)` → f-strings.
- **Docker image** rebuilt twice so C++ fixes survive `compose down` / Shutdown.



### Problems & fixes


| Problem                           | Symptom                                                | Root cause                                                                                              | Fix that worked                                                   |
| --------------------------------- | ------------------------------------------------------ | ------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------- |
| Blank noVNC after Run Episode     | tmux session dies; only stale `frame.jpg`              | `ros2 launch` aborts: `maprender_node` not in `lib/explorer_mission/`                                   | `install(PROGRAMS)` for Python nodes in `CMakeLists.txt`          |
| No `map` TF / no `/grid_map`      | `TF lookup failed: "map" … does not exist`             | `get_pose` IPC error (quaternion ctor); swallowed at debug level                                        | Explicit magnum quaternion from `(x,y,z,w)` components            |
| `/grid_map` empty or errors       | `get_map failed: get_topdown_view() … height`          | Habitat API needs vertical slice height                                                                 | Pass agent floor `position[1]`                                    |
| Exploration completes instantly   | `Received filtered frontiers (count=0)`; no navigation | Full navmesh published as FREE/OCCUPIED only — **zero UNKNOWN** cells; frontier = free∩unknown boundary | `explored_map.py` incremental reveal (`HABITAT_SENSOR_RANGE_M=4`) |
| ~120 s between scan and frontiers | Captured images at t+0; frontiers at t+120             | `explore_node` `future.wait_for` without executor spin                                                  | `MultiThreadedExecutor` on background thread                      |
| VLM client dies on first decision | `already been added to an executor`                    | `spin_some` in `viewsCb` while node is in `rclcpp::spin`                                                | Async VLM goal + `checkTimeout` timer; no nested spin             |
| Fixes lost after Shutdown         | Old bugs return                                        | `compose down` recreates container; `install/` baked in image, not mounted                              | Rebuild `habitat3-exploration:latest` after C++ changes           |




### Verified end state (castle scene)

- Filtered frontiers: **2** (was 0).
- Time to first filtered frontiers: **~0.7 s** (was ~120 s).
- Time to decision point: **~1.2 s**.
- Map cells (example): free ~19k, unknown ~160k (incremental reveal working).
- Tests: `test_explored_map.py` **7/7**; `test_frontier_detection` gtest **6/6**
(includes positive control + fully-known-map negative control).



### Tests added

- `sim/scripts/test_explored_map.py` — partial reveal → frontiers; full reveal →
no frontiers (negative control); wall blocking; doorway reach; mask accumulation.
- `test_frontier_detection.cpp` — `RevealedDiscHasFrontier`,
`FullyKnownMapHasNoFrontier_NegativeControl`, `FilteredFrontierWithinRange`.



### What did *not* work

- Publishing the **raw Habitat navmesh** as the occupancy grid — mathematically
frontier-free (no unknown cells).
- `spin_some` **inside action wait loops** — futures never complete; use a
background executor instead.
- `ament_python_install_package` **alone** for hybrid packages — does not install
`setup.py` `console_scripts`; need explicit `install(PROGRAMS)`.
- **In-container** `colcon build` **without image rebuild** — survives Stop/Reset
only; **Shutdown** (`compose down`) recreates from stale image.



### Elytra lifecycle note


| Action                     | Container                            | Fixes persist?        |
| -------------------------- | ------------------------------------ | --------------------- |
| Stop Episode               | Kept                                 | Yes                   |
| Reset Simulation           | `compose restart` (same container)   | Yes                   |
| Shutdown → start + connect | `compose down` → recreate from image | Only if image rebuilt |


`scripts/` (`habitat_engine.py`, `explored_map.py`) are bind-mounted — Python
changes are live immediately. C++ binaries require image rebuild or in-container
`colcon build --packages-select explorer_mission`.

### Key files

- `habitat3-exploration/sim/scripts/explored_map.py` — incremental reveal logic
- `habitat3-exploration/sim/scripts/habitat_engine.py` — `get_pose`, revealed `get_map`
- `habitat3-exploration/sim/scripts/test_explored_map.py` — reveal unit tests
- `habitat3-exploration/ros_workspace/src/explorer_mission/CMakeLists.txt` — Python node install
- `habitat3-exploration/ros_workspace/src/explorer_mission/src/explore_node.cpp` — background executor
- `habitat3-exploration/ros_workspace/src/explorer_mission/src/frontier_vlm_client_node.cpp` — no nested spin
- `habitat3-exploration/ros_workspace/src/explorer_mission/explorer_mission/vlm/vlm_node.py` — f-string logging
- `habitat3-exploration/ros_workspace/src/explorer_mission/test/test_frontier_detection.cpp` — regression tests



### Harmless noise (still present)

```
SSD Load Failure! ... skokloster-castle.scn exists but failed to load
```

Mesh-only GLB; `load_semantic_mesh=False`. Ignore.

### Still open

- VLM frontier **selection** needs `GEMINI_API_KEY` in `sim/.env`; without it the
stack finds frontiers and reaches a decision point but cannot query Gemini.
- `frontier_vlm_client` may log "No map image yet" on the first batch until
`maprender_node` publishes — retries on the next explore loop.

---



## 2026-06-24 (late) — VLM exploration stack migration (ROS 1 → ROS 2 Jazzy)



### Goal

Port the full `rtabmap_docker` VLM exploration pipeline into `habitat3-exploration`:
frontiers, graph, actions, explore orchestrator, VLM client/server, map renderer.
Replace `move_base` with discrete-move navigation for Habitat sim.

### What we built

- `explorer_msgs` extended with Frontier/Graph msgs, AddEdge/RunDijkstra srvs,
FrontierViewsProcess/Rotate360/PerceiveAndCapture actions.
- `explorer_mission` (ament_cmake + Python): C++ nodes `frontiers`, `graph_node`,
`actions`, `frontier_vlm_client`, `explore`; Python `vlm_node` (gemini-3.5-flash),
`maprender_node`. Libs: `frontier_detection`, `graph_logic`, `discrete_navigator`.
- **Habitat IPC** `get_pose` / `get_map`; `habitat_map_node` publishes `/grid_map`;
bridge publishes `/odom` + TF `map`→`base_link`.
- `exploration.launch.py` brings up bridge + map + full mission stack.
- `start_sim.sh` now launches `explorer_mission exploration.launch.py`.
- **Tests**: 4 gtest + 16 bridge pytest + 8 mission pytest = **28/28 pass**.



### move_base replacement

`explore_node` uses `DiscreteNavigator` (0.25 m steps, 10° turns) via
`/movement/discrete_move` action client — no Nav2 in sim image.

### Key files

- `habitat3-exploration/ros_workspace/src/explorer_mission/`
- `habitat3-exploration/ros_workspace/design_doc.md` (updated exploration contract)
- `habitat3-exploration/sim/scripts/habitat_engine.py` (get_pose, get_map)
- `habitat3-exploration/sim/scripts/run_ros_tests.sh` (gtest + pytest)

---



## 2026-06-24 — ROS 2 Jazzy shim for Habitat (topics + movement action)



### Goal

Expose Habitat over ROS 2 the way the real robot will be wired: publish raw RGB
(`/image_data`) and depth (`/depth_data`), and serve a movement action
(`/movement/discrete_move`) for forward/backward/turn — matching the elytra
`ros_workspace` contract used by drone-2026 (same API, swappable backend).

### What we built

- `habitat3-exploration/ros_workspace/` — new colcon workspace:
  - `explorer_msgs` (ament_cmake): `action/DiscreteMove.action`
  (`FORWARD/BACKWARD/TURN_LEFT/TURN_RIGHT`, `steps`).
  - `explorer_bridge` (ament_python): `explorer_bridge_node` publishes
  `/image_data` (rgb8) + `/depth_data` (32FC1) and serves
  `/movement/discrete_move`. Driver dispatch: `habitat | hardware | mock`.
  - `image_utils.py` (pure numpy↔Image), `habitat_ipc.py`, `habitat_driver.py`,
  `hardware_driver.py` (stub), `mock_driver.py` (tests).
- **Two-process split** — `habitat_sim` runs in **conda py3.9**
(`sim/scripts/habitat_engine.py`); `rclpy` runs in **system py3.12**. They talk
over a **Unix-domain socket** (`/tmp/habitat_engine.sock`) with a JSON-line
protocol (`get_obs`/`step`/`reset`/`shutdown`). Engine adds a `DEPTH` sensor and
explicit `ActuationSpec` (incl. `move_backward`).
- **Docker** bumped to **Ubuntu 24.04 + ROS 2 Jazzy** (`ros-base`,
`rosidl-default-generators`, colcon); conda/habitat/EGL stack preserved.
Build context moved to project root; `ros_workspace/src` bind-mounted; added
`.dockerignore`.
- **Tests** (separate files, with controls) under
`ros_workspace/src/explorer_bridge/test/` — harness positive/negative controls,
pure image-utils, mock-engine positive integration, negative integration.
**12/12 pass**; GPU smoke test ~145 FPS.
- **Movement Demo button** — `project.yaml` button + `run_movement_demo.sh` sends
forward 1, left 90° (9×10°), forward 2, right 90°, back 2. Added `oneshot`
button support to elytra (`runOneShotScript` in sim/ssh targets) so it runs via
`docker exec` **without** killing the episode's tmux session.



### Problems & fixes


| Problem                          | Symptom                                             | Root cause                                                                       | Fix that worked                                                                           |
| -------------------------------- | --------------------------------------------------- | -------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------- |
| Episode crash-loops, noVNC black | start script dies instantly                         | `ros2 launch` couldn't find node: installed to `bin/` not `lib/explorer_bridge/` | Add `setup.cfg` with `install_scripts=$base/lib/explorer_bridge` (matches drone pkg)      |
| Script aborts on ROS source      | `AMENT_TRACE_SETUP_FILES: unbound variable`         | `set -u` + ROS `setup.bash` references optional vars                             | Drop `-u` (use `set -eo pipefail`); isolate conda procs in subshells                      |
| noVNC black but topics fine      | `/image_data` streams, `frame.jpg` never updates    | system py3.12 (rclpy) has **no** `imageio`; write swallowed by try/except        | `write_jpeg_frame` uses **Pillow** (present), imageio fallback                            |
| Smoke test import error          | `_ARRAY_API not found` / numpy.core.multiarray fail | habitat-sim needs **numpy<2**                                                    | Pin `"numpy<2"` in conda pip install                                                      |
| Build fails (apt)                | pinned `ros-jazzy-*` versions "not found"           | exact deb versions not in repo                                                   | Unpin ROS packages                                                                        |
| Build fails (colcon)             | `ModuleNotFoundError: No module named 'em'`         | colcon used conda python for rosidl                                              | Force system python on PATH + `-DPython3_EXECUTABLE=/usr/bin/python3`; add `python3-empy` |
| Build context error              | `failed to checksum ... ros_workspace/log/latest`   | colcon symlinks copied into build context                                        | `.dockerignore` excludes `build/ log/ install/`; copy only `src/`                         |
| Movement button kills episode    | clicking demo stops the sim                         | normal buttons replace tmux session                                              | `oneshot: true` → `runOneShotScript` (exec, no tmux), stays enabled while `inFlight`      |




### What did *not* work

- Pinning ROS deb versions from drone-2026 — those exact builds aren't in the
Jazzy apt repo for this image; unpinning is required.
- Relying on `imageio` in the ROS process — it lives only in the conda env.
- Bind-mounting the whole `ros_workspace` over the image's built `install/` —
shadows the colcon build; mount `src/` only and rebuild in-container when needed.



### Robot autonomy note

The old `explore_episode.py` random-walker is **gone from the live path**. The
engine only steps on an action goal, so the agent stays put until a client (the
Movement Demo button, a manual `ros2 action send_goal`, or a future VLM policy)
drives `/movement/discrete_move`. This is intentional — movement is external,
exactly as it will be on the real robot.

### Key files

- `habitat3-exploration/ros_workspace/` — `explorer_msgs`, `explorer_bridge`, `design_doc.md`
- `habitat3-exploration/sim/scripts/habitat_engine.py` — conda engine + IPC
- `habitat3-exploration/sim/scripts/start_sim.sh` — engine + viewer + ROS bridge
- `habitat3-exploration/sim/scripts/run_movement_demo.sh` — demo action sequence
- `habitat3-exploration/sim/scripts/run_ros_tests.sh` — colcon build + pytest
- `habitat3-exploration/sim/docker/Dockerfile` — Noble + Jazzy + conda/habitat
- `habitat3-exploration/project.yaml` — `rosInstallSetupPath`, Movement Demo button
- elytra-bridge `simTarget.js` / `sshTarget.js` / `server.js` / `projectStore.js` / `App.jsx` — `oneshot` action support



### Harmless noise (still present)

```
SSD Load Failure! ... skokloster-castle.scn exists but failed to load
```

Mesh-only GLB; `load_semantic_mesh=False`. Ignore.

---



## 2026-06-11 — Live view pipeline (noVNC felt ~1 FPS)



### Goal

Make the noVNC live viewer match the ~15 FPS frame write rate logged by `explore_episode.py`.

### What we did

- Fixed JPEG temp-file crash (`frame.jpg.tmp` → `frame.tmp.jpg`).
- Replaced **feh** with `live_viewer.py` (OpenCV `cv2.imshow` on Xvfb).
- Tuned **x11vnc** in `ensure_display.sh`: `-wait 10 -defer 10 -threads`.
- `start_sim.sh` now always kills stale viewers and starts a fresh `live_viewer.py`.



### Problems & fixes


| Problem                                | Symptom                                                                          | Root cause                                                                                                                  | Fix that worked                                                           |
| -------------------------------------- | -------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------- |
| JPEG write crash                       | Episode stops after 1 step; `Could not find a backend to open ... frame.jpg.tmp` | `imageio` picks format from the **last** extension; `.tmp` is not JPEG                                                      | Write to `frame.tmp.jpg`, then `os.replace()` → `frame.jpg`               |
| noVNC ~1 FPS despite ~14.5 FPS in logs | Log says `~14.5 FPS` view frames; browser updates ~1/sec                         | **feh** `--reload` reloads the file but often **does not trigger X11 damage**; x11vnc only pushes occasional full refreshes | `live_viewer.py` with `cv2.imshow` — direct framebuffer updates           |
| Zombie feh                             | `pgrep` showed `[feh] <defunct>`; new viewer skipped                             | `start_sim.sh` used `if ! pgrep feh` — zombie PID blocked restart                                                           | Always `pkill` feh/live_viewer before starting; don't skip on pgrep alone |
| Misleading diagnosis                   | Assumed JPEG plugin missing                                                      | `imageio` test with `.tmp.jpg` worked fine                                                                                  | Check **filename extension**, not just format/quality args                |




### What did *not* work (or was insufficient)

- **Aligning feh** `--reload` **with** `HABITAT_VIEW_FPS` — helped in theory, did not fix noVNC; damage events were the real issue.
- **Writing JPEG faster (PNG → JPEG, rate-limited encode)** — fixed sim CPU/disk load and log FPS, but noVNC still ~1 FPS until viewer was replaced.
- **Assuming sim render FPS = viewer FPS** — smoke test ~250+ sim steps/s; viewer is a separate pipeline (encode → disk → X11 → VNC → browser).



### Harmless noise (ignore unless you need semantics)

```
SSD Load Failure! ... skokloster-castle.scn exists but failed to load
```

Mesh-only GLB scene; no semantic `.scn` needed. Set `load_semantic_mesh=False` in sim config.

### Key files

- `habitat3-exploration/sim/scripts/explore_episode.py` — writes `frame.jpg` at `HABITAT_VIEW_FPS`
- `habitat3-exploration/sim/scripts/live_viewer.py` — displays frames on `:1`
- `habitat3-exploration/sim/scripts/start_sim.sh` / `stop_sim.sh`
- `habitat3-exploration/sim/scripts/ensure_display.sh` — Xvfb + x11vnc + websockify

---



## 2026-06-10 (evening) — Reset simulation, display stack, elytra stop behavior



### Goal

Recover noVNC after **Reset Simulation**; stop conflating “stop episode” with “restart container”.

### What we did

- Added `ensure_display.sh` — (re)starts Xvfb, x11vnc, websockify if missing after container restart.
- `start_sim.sh` calls `ensure_display.sh` before launching viewer/episode.
- Elytra: **Stop Episode** no longer calls `resetSimulation()` unless `resetOnStop: true` (drone-2026 end-mission only; Habitat `stop-sim` does not reset).
- `simTarget.runScript` exports `DISPLAY=:1` explicitly.
- `simTarget.reset()` runs `ensure_display.sh` after compose restart.



### Problems & fixes


| Problem                | Symptom                           | Root cause                                                                                                    | Fix that worked                                                               |
| ---------------------- | --------------------------------- | ------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------- |
| noVNC dead after reset | `feh ERROR: Can't open X display` | `docker compose restart` kills **Xvfb**; entrypoint does not re-run; websockify may survive without a display | `ensure_display.sh` before feh/viewer; call from `reset()` and `start_sim.sh` |
| Stop killed whole sim  | Stop button restarted container   | Frontend called `resetSimulation()` on every `stopAction`                                                     | Only reset when `resetOnStop: true` in `project.yaml`                         |
| DISPLAY wrong in tmux  | Intermittent X failures           | `process.env.DISPLAY` on Windows host leaked into `docker exec` env                                           | Hardcode `DISPLAY=:1` in `simTarget.runScript`                                |




### What did *not* work

- Expecting **entrypoint alone** to fix display after reset — entrypoint runs once at container create, not on `compose restart`.
- Relying on **feh** without checking X is up — feh fails loudly; episode may still run headless.

---



## 2026-06-10 (afternoon) — Elytra-bridge bugs & local clone



### Goal

Debug Habitat + elytra together; fix sim mode assuming drone-2026.

### What we did

- Cloned **elytra-bridge** into `elytra-bridge/` (local fixes; push to GitHub when ready).
- Commits on `main` (local):
  - `e8d134c` — sim mode project-agnostic (`composeService`, `sim.user`, ROS env only when configured; hotswap `relPath` crash).
  - `99792b7` — UI sync: `connectedProject` in `/drone/status`; adopt session at boot.
  - `ccd6768` — persist session in `backend/.elytra/session.json`; re-adopt running sim after backend restart.
  - `3e67fef` — fix project UI desync on reload.
- Tmux log: retain last output when session ends; reconcile `inFlight` when tmux session gone.
- Smoke test: suppress harmless semantic SSD noise; `load_semantic_mesh=False`.



### Problems & fixes


| Problem                       | Symptom                                             | Root cause                                                                                        | Fix that worked                                                        |
| ----------------------------- | --------------------------------------------------- | ------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------- |
| Connect fails                 | `docker compose ... build sim` exit 1               | Compose service named `habitat` but elytra runs `build **sim**`                                   | Rename service to `sim` in `docker-compose.yml` (name is load-bearing) |
| Build fails after rename      | `parent snapshot ... does not exist`                | Corrupted Docker BuildKit cache                                                                   | `docker builder prune -af`                                             |
| Habitat banner, drone buttons | Status says Habitat; buttons/mission are drone-2026 | Frontend: status from API vs buttons from **local default project**                               | Adopt `connectedProject` from `/drone/status` when connected           |
| “Random” UI on refresh        | Sometimes correct, sometimes drone default          | Backend session **in-memory only**; `node --watch` restarts wipe it while container keeps running | Persist `session.json`; re-adopt on startup                            |
| Start button stuck disabled   | `inFlight` true after script exits                  | Tmux session ended but session state not cleared                                                  | Reconcile on `/drone/tmux-log` when `!hasSession`                      |
| Tmux log goes empty           | Output disappears when session ends                 | `capture-pane` only works while session exists                                                    | Cache `lastTmuxLog` on backend                                         |
| Sim exec as wrong user        | Habitat runs as root; drone expects `sim` user      | Hardcoded `sim` user in `runScript`                                                               | `sim.user` in project.yaml; empty = container default                  |
| Multiple elytra instances     | Port 5173/8787 confusion                            | Old dev servers still running                                                                     | Kill by port; use clone on 8788/5174 for agent testing                 |




### What did *not* work

- **Only fixing the frontend default project** — without backend session persistence, refresh after backend restart still looked “random”.
- **Assuming one elytra instance** — always check `netstat`/task manager for stale node/vite on 5173 and 8787.



### Ops notes

- Clear stale elytra: stop extra `node`/`vite` on 5173/8787; optional `docker compose down` for habitat project.
- Dev clone ports: backend **8788**, frontend **5174** (avoid collision with primary instance).

---



## 2026-06-10 (morning) — Habitat 3.0 + elytra project bootstrap



### Goal

Stand up Habitat 3.0 (habitat-sim/lab **v0.3.1**) as an elytra-bridge project package; install agent-skills as Cursor rules; GPU rendering on WSL2 + Docker Desktop.

### What we built

- `habitat3-exploration/` — `project.yaml`, `sim/` (Docker, scripts), stub `real/`, missions mount.
- **Docker image** — Ubuntu 22.04 + Miniforge + habitat-sim 0.3.1 headless + habitat-lab v0.3.1 + Xvfb/x11vnc/noVNC/tmux.
- **Scripts** — `smoke_test.py`, `explore_episode.py`, `start_sim.sh`, `stop_sim.sh`, `download_data.sh`.
- `.cursor/rules/` — 28 agent-requested rules from agent-skills pack.
- `%UserProfile%\.wslconfig` — memory cap, `autoMemoryReclaim=gradual`, `sparseVhd=true`.



### Problems & fixes (Habitat / GPU / WSL2)


| Problem                      | Symptom                                       | Root cause                                                    | Fix that worked                                                                                                                                            |
| ---------------------------- | --------------------------------------------- | ------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Dataset download fails       | git LFS errors                                | `git-lfs` not in image                                        | Add `git-lfs` to Dockerfile; `git lfs install`                                                                                                             |
| Git Bash path mangling       | `docker exec` breaks paths                    | MSYS converts `/data/...`                                     | Prefix with `MSYS_NO_PATHCONV=1`                                                                                                                           |
| No EGL / CUDA device 0       | `unable to find EGL device for CUDA device 0` | WSL2 has no native NVIDIA EGL; GL goes through Mesa **d3d12** | Compose env: `LD_LIBRARY_PATH=/usr/lib/wsl/lib`, `GALLIUM_DRIVER=d3d12`, `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`, mount `/usr/lib/wsl`, device `/dev/dxg` |
| CUDA↔EGL matching            | Habitat can't match CUDA device to EGL        | d3d12 EGL lacks `EGL_CUDA_DEVICE_NV`                          | `HABITAT_GPU_DEVICE_ID=-1` in compose + sim scripts                                                                                                        |
| Segfault on renderer init    | Crash when creating RGB sensor                | Conda **Mesa/GL** libs shadow system glvnd                    | Remove conda `libGL`* / `libOpenGL*`; use system `libopengl0` + glvnd                                                                                      |
| `sim.previous_step_collided` | AttributeError in explore episode             | API change in habitat-sim 0.3.1                               | `collided = bool(obs.get("collided", False))`                                                                                                              |
| Slow noVNC (first pass)      | ~1 FPS                                        | PNG every sim step + feh reload cap                           | JPEG + rate-limited `HABITAT_VIEW_FPS` (see 2026-06-11 for viewer fix)                                                                                     |




### What did *not* work

- **Default NVIDIA EGL vendor** (`10_nvidia.json`) on WSL2 Docker — no EGL devices; needed Mesa d3d12 path.
- `gpu_device_id=0` without bypass — CUDA/EGL enumeration fails on WSL2.
- **Keeping conda OpenGL libs** — segfault in Magnum renderer creation.
- **Large** `nvidia/cudagl` **base image** — avoided; plain Ubuntu + runtime NVIDIA toolkit injection is enough with correct WSL env.



### Verified end state (2026-06-10)

- Smoke test: D3D12 NVIDIA renderer, ~100–137 FPS stepping.
- Episode via tmux + elytra buttons; noVNC on `http://localhost:6080`.
- Scene data bind-mounted at `habitat3-exploration/sim/data/` → `/data`.



### Key paths


| Path                                                 | Purpose                             |
| ---------------------------------------------------- | ----------------------------------- |
| `habitat3-exploration/project.yaml`                  | Elytra project descriptor           |
| `habitat3-exploration/sim/docker/docker-compose.yml` | **Service must be named** `sim`     |
| `habitat3-exploration/sim/scripts/`                  | Runtime scripts (bind-mounted live) |
| `elytra-bridge/`                                     | Local middleware clone              |
| `.cursor/rules/`                                     | Agent skills as Cursor rules        |




### Environment cheatsheet (WSL2 + Habitat Docker)

```yaml
# docker-compose.yml — WSL2 GPU rendering
LD_LIBRARY_PATH: /usr/lib/wsl/lib
__EGL_VENDOR_LIBRARY_FILENAMES: /usr/share/glvnd/egl_vendor.d/50_mesa.json
GALLIUM_DRIVER: d3d12
MESA_D3D12_DEFAULT_ADAPTER_NAME: NVIDIA
HABITAT_GPU_DEVICE_ID: "-1"
devices:
  - /dev/dxg
volumes:
  - /usr/lib/wsl:/usr/lib/wsl:ro
```

```bash
# Windows Git Bash — avoid path conversion
MSYS_NO_PATHCONV=1 docker exec habitat3-sim ...
```



### Still TODO (as of 2026-06-11)

- Push elytra-bridge commits to GitHub when ready.
- Habitat → ROS bridge (Habitat is not ROS-native).
- VLM policy in `choose_action()` in `explore_episode.py`.
- Populate `real/` when physical robot exists.

