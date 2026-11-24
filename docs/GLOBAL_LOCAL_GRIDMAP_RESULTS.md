# Global/local grid-map split — results (JmbYfDe2QKZ, greedy brain, discrete lattice nav)

Native Ubuntu + Docker (RTX 4050, NVIDIA EGL), Nov 23 2026. Config:
`habitat3-exploration/experiments/configs/gridmap_split.yaml`, driven per seed by
`experiments/run_gridmap_split_interleaved.sh` (baseline, split, [split_opt] back to back).
Table produced by `experiments/gridmap_split_report.py`. This doc covers seeds 0–5;
seeds 6–9 were still running when it was written. The full table is regenerated
automatically into `sim/data/experiments/gridmap_split_report_final.md` (not in git) when that batch ends.

Cells:
- **greedy_baseline**: current system (one add-only grid, r = 0.20 m + 0.05 m inflation).
- **greedy_gridmap_split**: global add-only map gives thinned waypoints (1 m), overwriting 8 m local
  window plans the exact steps with r = 0.12 m. Stuck → deflated (r = 0.10) recovery to a recent safe pose.
- **greedy_gridmap_split_opt** (added from seed 3): split + if the prudent global plan to a frontier fails,
  try an optimistic overlay plan (r = 0.10) before the frontier can be judged inaccessible.

## Per-run table

| cell | seed | coverage | termination | early? | steps | wall s | stuck events | NEW retried OK after recovery | split recov ok/try | frontiers killed | soft-skipped | inaccessible verdicts | false-unreachable (navmesh) | optimistic global ok/plans | waypoints skipped/total |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| greedy_baseline | 0 | 0.771 | success | yes | 470 | 78 | 3 | 1 | - | 16 | 0 | 14 | 0 | - | - |
| greedy_gridmap_split | 0 | 0.811 | success | yes | 351 | 53 | 2 | 0 | 2/2 | 15 | 0 | 13 | 0 | - | 1/40 |
| greedy_baseline | 1 | 0.378 | success | yes | 0 | 2 | 0 | 0 | - | 0 | 0 | 0 | 0 | - | - |
| greedy_gridmap_split | 1 | 0.901 | success | no | 787 | 120 | 3 | 0 | 3/3 | 14 | 0 | 11 | 0 | - | 2/94 |
| greedy_baseline | 2 | 0.901 | success | no | 664 | 146 | 4 | 1 | - | 16 | 0 | 13 | 9 | - | - |
| greedy_gridmap_split | 2 | 0.880 | success | yes | 667 | 116 | 5 | 0 | 2/5 | 22 | 3 | 20 | 8 | - | 28/83 |
| greedy_baseline | 3 | 0.901 | success | no | 700 | 119 | 3 | 0 | - | 9 | 0 | 6 | 6 | - | - |
| greedy_gridmap_split | 3 | 0.897 | success | no | 451 | 110 | 2 | 1 | 0/2 | 13 | 0 | 12 | 7 | 0/0 | 0/64 |
| greedy_gridmap_split_opt | 3 | 0.901 | success | no | 1178 | 181 | 5 | 1 | 3/5 | 11 | 0 | 7 | 5 | 3/14 | 12/141 |
| greedy_baseline | 4 | 0.662 | success | yes | 173 | 44 | 2 | 2 | - | 9 | 0 | 9 | 5 | - | - |
| greedy_gridmap_split | 4 | 0.879 | success | yes | 534 | 91 | 2 | 0 | 1/2 | 18 | 0 | 16 | 4 | 0/0 | 9/62 |
| greedy_gridmap_split_opt | 4 | 0.901 | success | no | 833 | 138 | 3 | 1 | 2/3 | 9 | 0 | 7 | 2 | 5/10 | 3/97 |
| greedy_baseline | 5 | 0.893 | success | no | 448 | 99 | 3 | 2 | - | 16 | 0 | 15 | 10 | - | - |
| greedy_gridmap_split | 5 | 0.901 | success | no | 688 | 122 | 2 | 1 | 1/2 | 13 | 0 | 12 | 11 | 0/0 | 3/81 |
| greedy_gridmap_split_opt | 5 | 0.744 | stuck | yes | 450 | 340 | 23 | 0 | 1/23 | 2 | 22 | 1 | 1 | 0/1 | 2/29 |

Degenerate starts (0 steps: initial scan found no live frontiers, ends before any navigation, so the split cannot matter) are excluded below.

| cell | runs | mean coverage | median coverage | reached ≥0.89 | early terminations | mean steps | mean stuck events |
|---|---|---|---|---|---|---|---|
| greedy_baseline | 5 | 0.825 | 0.893 | 3/5 | 2/5 | 491 | 3.0 |
| greedy_gridmap_split | 6 | 0.878 | 0.889 | 3/6 | 3/6 | 580 | 2.7 |
| greedy_gridmap_split_opt | 3 | 0.848 | 0.901 | 2/3 | 1/3 | 820 | 10.3 |

Columns: *frontiers killed* = frontiers removed for good ("this frontier is inaccessible");
the termination column keeps "success" (no accessible frontier left) separate from "stuck".
*false-unreachable* = inaccessible verdicts the GT navmesh says were actually reachable
(only valid from seed 2 on; seeds 0–1 ran before the gt_navmesh_client JSON-parsing fix, so they show 0).

## Read

1. **There's no clear coverage win, and the sample is small.** Split mean coverage was 0.878 vs 0.825 for
   baseline, but most of that gap is one bad baseline run (seed 4: 0.662). The medians are equal
   (0.889 vs 0.893). Success at ≥0.89 was 3/6 for split vs 3/5 for baseline. Run-to-run variance in this sim is large: the same
   baseline seed 0 gave 0.901 in one earlier campaign and 0.771 here. Seeds aren't
   deterministic, so pairing runs by seed means little.
2. **Recovery works mechanically, but it isn't where the losses come from.** Split recovery succeeded 9 of 16 attempts in
   the split cell. Stuck events dropped only slightly (2.7 vs 3.0 per run). No baseline or split run ended "stuck".
   Every early termination was "no accessible frontier left", meaning frontiers had been killed.
3. **The real lever is false "inaccessible" verdicts from the prudent global map.** From seed 2 on,
   the navmesh says 30 of 43 baseline inaccessible verdicts were actually reachable. The split
   keeps the prudent global gate, so it doesn't change this (30 of 60).
4. **The optimistic-global variant goes after that, with mixed results (3 runs).** It reached 0.901 on seeds 3 and 4,
   with fewer kills (11 and 9) and fewer false verdicts. On seed 5 it drove into a tight spot at r = 0.10 and
   ended *stuck/wedged* (23 stuck events, 0.744). That's the expected cost of optimism. Next steps: cap
   optimistic attempts per frontier, and/or require local-map evidence (an actually observed gap)
   before trusting an optimistic plan.
5. Episode cost: the split needs more steps (580 vs 491 mean) because it covers more before
   stopping. Wall time is similar.

## Caveats
- Baseline seed 1 is a degenerate start: 0 steps, with no live frontier after the initial scan. It's pre-existing
  and excluded from the aggregates.
- 5–6 runs per cell (3 for split_opt). These aren't statistically meaningful differences. 20+ seeds per cell
  would be needed to separate ~0.05 coverage effects at this variance.
- The event logs are partial for some runs, so the counts come from the explore node's summary JSON.

## Canon (2026-11-23)

After the 50-seed run (`gridmap_split_opt_50_report.md`: 40/48 non-degenerate runs reached ~90%, 8/48 real failures), Isaac declared **split + optimistic global retry** the default nav mode.

- `ExplorationProfile` defaults: `gridmap_split: true`, `split_optimistic_global: true`.
- `/explore` defaults: `gridmap_split=true`, `split_optimistic_global=true`; mapper `publish_local_grid=true`.
- Old modes stay selectable per config cell: `gridmap_split: false` (legacy single add-only map; the params file now says so explicitly) or `split_optimistic_global: false` (plain split).
- Discrete lattice nav unchanged.
