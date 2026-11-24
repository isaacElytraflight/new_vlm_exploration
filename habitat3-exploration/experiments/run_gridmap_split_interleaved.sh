#!/usr/bin/env bash
# Interleave baseline / split per seed so a partial batch still gives pairs.
# Usage: experiments/run_gridmap_split_interleaved.sh FIRST_SEED LAST_SEED
# Each seed is its own campaign dir (ablation_run_*); the list is appended to
# sim/data/experiments/gridmap_split_campaigns.txt for the report script.
set -u
cd "$(dirname "$0")/.."
first=${1:-0}
last=${2:-4}
list=sim/data/experiments/gridmap_split_campaigns.txt
for seed in $(seq "$first" "$last"); do
  cfg=$(mktemp /tmp/gridmap_split_seed${seed}_XXXX.yaml)
  sed -e "s/^n_runs_per_cell: .*/n_runs_per_cell: 1/" \
      -e "s/^  start: .*/  start: ${seed}/" experiments/configs/gridmap_split.yaml > "$cfg"
  before=$(ls -d sim/data/experiments/ablation_run_* 2>/dev/null | sort | tail -1)
  echo "=== seed ${seed} $(date) ==="
  python3 -u -m experiments.run_experiment "$cfg" --fresh
  after=$(ls -d sim/data/experiments/ablation_run_* 2>/dev/null | sort | tail -1)
  [ "$after" != "$before" ] && echo "$after" >> "$list"
done
echo "=== done $(date) ==="
