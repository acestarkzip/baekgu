#!/usr/bin/env bash
# Insurance policy set (2026-12-24): retrain the exact #6 recipe at other FIXED rotor inertias.
# #6 (fixed 0.018) holds only at 0.009-0.018; randomizing inertia (#8) failed. So train one policy per
# inertia band and pick the one matching the measured C018 value later.
# Run on the Ubuntu laptop from ~/baekgu-repo after extracting experiments to /tmp/g:
#   nohup bash /tmp/g/experiments/gait-c018/run_armature_set.sh 0.005 0.028 > ~/armature_set.log 2>&1 &
set -euo pipefail
cd ~/baekgu-repo
G=/tmp/g/experiments/gait-c018
E=/tmp/g/experiments/servo-c018/eval_walk_load.py
D=~/BAEKGU/logs/armature_set_2026-12-24
mkdir -p "$D"
for J0 in "$@"; do
  echo "== J=$J0 setup $(date +%H:%M)"
  # same as #6: no acceleration limit in training, old joint clip, fixed armature, no randomization
  python3 $G/apply_servo_profile.py --accel 0
  python3 $G/apply_joint_range.py --restore
  python3 $G/apply_armature_random.py --restore
  python3 $G/apply_armature.py --armature "$J0"
  "$LAB/isaaclab.sh" -p $G/check_action_offset.py --headless 2>&1 | grep -q OFFSET_OK || { echo "OFFSET check failed"; exit 1; }
  echo OFFSET_OK
  echo "== J=$J0 teacher $(date +%H:%M)"
  "$LAB/isaaclab.sh" -p isaac_lab/train.py --headless --max_iterations 1500 > "$D/teacher_j$J0.log" 2>&1
  T=$(ls -td isaac_lab/runs/yertle_flat/*/ | head -1)
  grep -q "armature: $J0" "$T/params/env.yaml" && echo "T $J0 $T (armature in env.yaml)" || echo "WARN armature $J0 not found in $T/params/env.yaml"
  echo "== J=$J0 distill $(date +%H:%M)"
  "$LAB/isaaclab.sh" -p isaac_lab/distill.py --headless --teacher "${T}model_1499.pt" > "$D/distill_j$J0.log" 2>&1
  S=$(ls -td isaac_lab/runs/yertle_flat_distill/*/ | head -1)model_299.pt
  echo "S $J0 $S"
  echo "== J=$J0 evals $(date +%H:%M)"
  for J in 0 0.005 0.009 0.018 0.028 0.035; do
    "$LAB/isaaclab.sh" -p $E --headless --student --checkpoint "$S" --linkage isaac_lab/linkage_D2.csv --extra_mass 0.15 \
      --armature $J --accel 40 --link_profile --delay_min 2 --delay_max 3 > "$D/p${J0}_j${J}_a40.log" 2>&1
  done
done
python3 $G/apply_armature.py --armature 0.018   # leave the laptop at the #6 setting
bash ~/BAEKGU/backup.sh | tail -1
echo "SET_DONE $(date +%H:%M)"
