#!/bin/bash
# mjlab policy 4 and policy #6 in Isaac Lab, same conditions. Evaluation only: trains nothing, changes nothing in the clone.
# Run on the Ubuntu laptop from the clone that trained #6 (it has the patched isaac_lab/):  bash <this file>
# SEEDS="1 2 3" bash <this file> repeats every run with other random draws (falls vary a lot between draws).
# RUNS="6_checkpoint 4_pairs" runs only these. 6_stale repeats the reading order used until 2026-12-28. 6_checkpoint also prints where checkpoint and export differ.
# Needs $LAB (Isaac Lab folder). Policies are private and found on the laptop. About 1-2 min per run.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${OUT:-$HOME/BAEKGU/logs/isaac_policy4_$(date +%Y-%m-%d_%H%M)}"
P4="${P4:-$HOME/policy_mjlab4}"
C6="${C6:-$(find "$PWD/isaac_lab/runs" -path '*2026-12-23_08-49-32/model_299.pt' 2>/dev/null | head -1)}"
P6="${P6:-$(find "$HOME" -maxdepth 6 -name policy.json -not -path '*/.*' -exec grep -l '2026-12-23_08-49-32' {} + 2>/dev/null | head -1 | xargs -r dirname)}"
[ -x "$LAB/isaaclab.sh" ] || { echo "LAB is not set to the Isaac Lab folder"; exit 1; }
[ -f isaac_lab/linkage_D2.csv ] || { echo "run this from the clone that trained #6"; exit 1; }
[ -f "$P4/policy.json" ] || { echo "no exported policy 4 in $P4"; exit 1; }
[ -f "$C6" ] || { echo "checkpoint of #6 not found: set C6"; exit 1; }
mkdir -p "$OUT"
run() {
  name=$1; shift
  [ -z "$RUNS" ] || [[ " $RUNS " == *" ${name%%_seed*} "* ]] || return 0
  echo "== $name"
  "$LAB/isaaclab.sh" -p "$HERE/eval_walk_load.py" --headless --label "$name" --linkage isaac_lab/linkage_D2.csv --extra_mass 0.15 \
    --accel 40 --link_profile --delay_min 2 --delay_max 3 "$@" > "$OUT/$name.log" 2>&1
  grep -E "^(compare|exported policy|servo pairs|servo profile|armature override|linkage_D2 |(stop|forward|backward|left|right|turn) )|Error" "$OUT/$name.log" \
    || { echo "no result, last lines:"; tail -5 "$OUT/$name.log"; }
}
for seed in ${SEEDS:-none}; do
  S=(); T=""
  [ "$seed" = none ] || { S=(--seed "$seed"); T="_seed$seed"; }
  run "6_checkpoint$T" --student --checkpoint "$C6" --armature 0.018 ${P6:+--compare "$P6"} "${S[@]}"
  run "6_stale$T" --student --checkpoint "$C6" --armature 0.018 --stale_command "${S[@]}"
  if [ -n "$P6" ]; then    # must agree with the checkpoint runs
    run "6_exported$T" --policy "$P6" --armature 0.018 "${S[@]}"
    run "6_exported_pairs$T" --policy "$P6" --servo_pairs "${S[@]}"    # same route as 4_pairs
  else echo "== 6_exported$T: export folder not found, skipped"; fi
  run "4_exported$T" --policy "$P4" --armature 0.018 "${S[@]}"
  run "6_pairs$T" --student --checkpoint "$C6" --servo_pairs "${S[@]}"
  run "4_pairs$T" --policy "$P4" --servo_pairs "${S[@]}"
done
echo "ALL_DONE $OUT"
