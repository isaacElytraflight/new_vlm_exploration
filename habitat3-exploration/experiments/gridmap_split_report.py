#!/usr/bin/env python3
"""Markdown table for a gridmap_split campaign (baseline vs split, per seed).

    python3 experiments/gridmap_split_report.py sim/data/experiments/<campaign_dir> [...]
    python3 experiments/gridmap_split_report.py sim/data/experiments/gridmap_split_campaigns.txt
"""

from __future__ import annotations

import json
import statistics
import sys
from pathlib import Path

SUCCESS_COV = 0.89


def load(campaign: Path):
    rows = []
    for d in sorted(campaign.iterdir()):
        mp = d / "run_metrics.json"
        if not d.is_dir() or not mp.exists():
            continue
        m = json.loads(mp.read_text())
        s = m.get("explore_summary") or {}
        cell, _, seed = d.name.rpartition("_seed")
        cov = float(m.get("final_coverage") or 0.0)
        reason = str(m.get("termination_reason") or m.get("status"))
        rows.append(
            {
                "cell": cell,
                "seed": int(seed),
                "status": m.get("status"),
                "cov": cov,
                "reason": reason,
                "early": reason != "success" or cov < SUCCESS_COV,
                "steps": s.get("episode_steps"),
                "wall_s": s.get("episode_wall_s"),
                "dist_m": m.get("distance_m"),
                "stuck": s.get("stuck_events", m.get("stuck_events")),
                "recov": s.get("recovery_success", m.get("recovery_success")),
                "killed": s.get("frontiers_killed"),
                "soft": s.get("frontiers_soft_skipped"),
                "inacc": s.get("inaccessible_verdicts"),
                "false_unr": s.get("false_unreachable_count"),
                "split_rec": (
                    f"{s.get('split_recovery_success', 0)}/{s.get('split_recovery_attempts', 0)}"
                    if s.get("gridmap_split")
                    else "-"
                ),
                "opt": (
                    f"{s.get('split_optimistic_success', 0)}/{s.get('split_optimistic_plans', 0)}"
                    if "split_optimistic_plans" in s and s.get("gridmap_split")
                    else "-"
                ),
                "wp_skip": (
                    f"{s.get('split_waypoints_skipped', 0)}/{s.get('split_waypoints_total', 0)}"
                    if s.get("gridmap_split")
                    else "-"
                ),
            }
        )
    return rows


def fmt(v, nd=0):
    if v is None:
        return "n/a"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def main(argv):
    rows = []
    for arg in argv[1:]:
        p = Path(arg)
        if p.suffix == ".txt":
            for line in p.read_text().split():
                rows += load(Path(line))  # relative to habitat3-exploration/
        else:
            rows += load(p)
    out = []
    out.append(
        "| cell | seed | coverage | termination | early? | steps | wall s | stuck events | "
        "NEW retried OK after recovery | split recov ok/try | frontiers killed | soft-skipped | "
        "inaccessible verdicts | false-unreachable (navmesh) | optimistic global ok/plans | waypoints skipped/total |"
    )
    out.append("|" + "---|" * 16)
    for r in sorted(rows, key=lambda r: (r["seed"], r["cell"])):
        out.append(
            f"| {r['cell']} | {r['seed']} | {r['cov']:.3f} | {r['reason']} | "
            f"{'yes' if r['early'] else 'no'} | {fmt(r['steps'])} | {fmt(r['wall_s'], 0)} | "
            f"{fmt(r['stuck'])} | {fmt(r['recov'])} | {r['split_rec']} | {fmt(r['killed'])} | "
            f"{fmt(r['soft'])} | {fmt(r['inacc'])} | {fmt(r['false_unr'])} | {r['opt']} | {r['wp_skip']} |"
        )
    out.append("")
    out.append(
        "Degenerate starts (0 steps: initial scan found no live frontiers, ends before any "
        "navigation, so the split cannot matter) are excluded below."
    )
    out.append("")
    out.append("| cell | runs | mean coverage | median coverage | reached ≥0.89 | early terminations | mean steps | mean stuck events |")
    out.append("|---|---|---|---|---|---|---|---|")
    for cell in sorted({r["cell"] for r in rows}):
        rs = [r for r in rows if r["cell"] == cell and r["steps"] != 0]
        if not rs:
            continue
        covs = [r["cov"] for r in rs]
        steps = [r["steps"] for r in rs if r["steps"] is not None]
        stuck = [r["stuck"] for r in rs if r["stuck"] is not None]
        out.append(
            f"| {cell} | {len(rs)} | {statistics.mean(covs):.3f} | {statistics.median(covs):.3f} | "
            f"{sum(c >= SUCCESS_COV for c in covs)}/{len(rs)} | {sum(r['early'] for r in rs)}/{len(rs)} | "
            f"{statistics.mean(steps):.0f} | {statistics.mean(stuck):.1f} |"
            if steps and stuck
            else f"| {cell} | {len(rs)} | {statistics.mean(covs):.3f} | | | | | |"
        )
    print("\n".join(out))


if __name__ == "__main__":
    main(sys.argv)
