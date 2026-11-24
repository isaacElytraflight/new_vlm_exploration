"""Per-seed + aggregate brain comparison report (markdown).

    python3 experiments/brains_report.py NAME=campaign_parent_dir [NAME=dir ...] [--vlm-log path]

Each parent dir holds seed<N>/<cell>/run_metrics.json (one run per seed).
Runs with 0 episode steps (no frontier at the first scan) are degenerate and
excluded from aggregates, as in tonight's gridmap reports.
"""
from __future__ import annotations

import json
import statistics as st
import sys
from pathlib import Path


def load(parent: Path) -> dict[int, dict]:
    out: dict[int, dict] = {}
    for seed_dir in sorted(parent.glob("seed*")):
        try:
            seed = int(seed_dir.name[4:])
        except ValueError:
            continue
        for mp in seed_dir.glob("*/run_metrics.json"):
            m = json.loads(mp.read_text())
            s = m.get("explore_summary") or {}
            bins_p = mp.parent / "metrics" / "revisit_bins.json"
            mean_rev = None
            if bins_p.exists():
                bins = {int(k): int(v) for k, v in json.loads(bins_p.read_text()).items()}
                tot = sum(bins.values())
                mean_rev = sum(k * v for k, v in bins.items()) / tot if tot else None
            out[seed] = {
                "cov": float(m.get("final_coverage") or 0.0),
                "dist": float(m.get("distance_m") or 0.0),
                "steps": int(s.get("episode_steps") or 0),
                "wall": float(m.get("duration_s") or 0.0),
                "stuck": int(s.get("stuck_events") or 0),
                "killed": int(s.get("frontiers_killed") or 0),
                "false_unreach": int(m.get("false_unreachable_count") or 0),
                "term": str(m.get("termination_reason") or m.get("status") or ""),
                "rev": mean_rev,
            }
    return out


def fmt(v, nd=3):
    return "–" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def agg(rows: list[dict]) -> dict:
    real = [r for r in rows if r["steps"] > 0]
    if not real:
        return {"n": 0, "deg": len(rows)}
    covs = [r["cov"] for r in real]
    revs = [r["rev"] for r in real if r["rev"] is not None]
    return {
        "n": len(real), "deg": len(rows) - len(real),
        "cov_mean": st.mean(covs), "cov_med": st.median(covs),
        "cov_sd": st.pstdev(covs),
        "reach90": sum(c >= 0.89 for c in covs),
        "dist": st.mean(r["dist"] for r in real),
        "cov_per_100m": st.mean(r["cov"] / r["dist"] * 100 for r in real if r["dist"] > 0),
        "wall": st.mean(r["wall"] for r in real),
        "stuck": st.mean(r["stuck"] for r in real),
        "false_unreach": st.mean(r["false_unreach"] for r in real),
        "rev": st.mean(revs) if revs else None,
        "success": sum(r["term"] == "success" for r in real),
    }


def main(argv: list[str]) -> None:
    vlm_log = None
    cells: list[tuple[str, Path]] = []
    it = iter(argv)
    for a in it:
        if a == "--vlm-log":
            vlm_log = Path(next(it))
            continue
        name, _, d = a.partition("=")
        cells.append((name, Path(d)))
    data = {name: load(d) for name, d in cells}
    seeds = sorted(set().union(*[set(v) for v in data.values()]))
    print("## Aggregates (0-step degenerate starts excluded)\n")
    print("| brain | runs | degenerate | mean cov | median | sd | reached ~90% | ended `success` | "
          "mean distance m | cov per 100 m | mean wall s | mean stuck | mean false-unreachable | mean revisit count |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for name, rows in data.items():
        a = agg(list(rows.values()))
        if a["n"] == 0:
            print(f"| {name} | 0 | {a['deg']} |" + " – |" * 11)
            continue
        print(f"| {name} | {a['n']} | {a['deg']} | {a['cov_mean']:.3f} | {a['cov_med']:.3f} | "
              f"{a['cov_sd']:.3f} | {a['reach90']}/{a['n']} | {a['success']}/{a['n']} | {a['dist']:.1f} | "
              f"{a['cov_per_100m']:.3f} | {a['wall']:.0f} | {a['stuck']:.1f} | {a['false_unreach']:.1f} | "
              f"{fmt(a['rev'], 2)} |")
    # Paired comparison on seeds both brains ran non-degenerately.
    if len(cells) == 2:
        (na, da), (nb, db) = [(n, data[n]) for n, _ in cells]
        common = [s for s in seeds if s in da and s in db and da[s]["steps"] > 0 and db[s]["steps"] > 0]
        if common:
            diffs = [db[s]["cov"] - da[s]["cov"] for s in common]
            ddist = [db[s]["dist"] - da[s]["dist"] for s in common]
            wins = sum(d > 0.005 for d in diffs)
            losses = sum(d < -0.005 for d in diffs)
            print(f"\n**Paired on {len(common)} seeds ({nb} minus {na}):** mean coverage diff "
                  f"{st.mean(diffs):+.3f}, distance diff {st.mean(ddist):+.1f} m; "
                  f"{nb} better on {wins}, worse on {losses}, tied (±0.005) on {len(common) - wins - losses}.")
    if vlm_log and vlm_log.exists():
        recs = [json.loads(l) for l in vlm_log.read_text().splitlines() if l.strip()]
        if recs:
            lat = [r["latency_s"] for r in recs]
            fb = sum(bool(r.get("fallback")) for r in recs)
            per_seed: dict[str, int] = {}
            for r in recs:
                per_seed[r.get("seed", "")] = per_seed.get(r.get("seed", ""), 0) + 1
            choice1 = sum(r.get("choice") == 1 for r in recs)
            print(f"\n**VLM decisions:** {len(recs)} total over {len(per_seed)} seeds "
                  f"(mean {len(recs) / max(1, len(per_seed)):.1f}/run); latency mean {st.mean(lat):.2f} s, "
                  f"median {st.median(lat):.2f} s, max {max(lat):.1f} s; unparseable/failed -> nearest "
                  f"fallback {fb} ({fb / len(recs):.0%}); picked the nearest frontier (label 1) "
                  f"{choice1} ({choice1 / len(recs):.0%}). Model: {recs[-1].get('model')}.")
    print("\n## Per seed\n")
    hdr = " | ".join(f"{n} cov / dist m / steps / end" for n, _ in cells)
    print(f"| seed | {hdr} |")
    print("|---|" + "---|" * len(cells))
    for s in seeds:
        parts = []
        for n, _ in cells:
            r = data[n].get(s)
            parts.append("–" if r is None else
                         f"{r['cov']:.3f} / {r['dist']:.0f} / {r['steps']} / {r['term']}"
                         + (" (degenerate)" if r["steps"] == 0 else ""))
        print(f"| {s} | " + " | ".join(parts) + " |")


if __name__ == "__main__":
    main(sys.argv[1:])
