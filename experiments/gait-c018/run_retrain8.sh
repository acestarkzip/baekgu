#!/usr/bin/env bash
# Retrain #8 (2026-12-24): #6 settings + armature U(0.003, 0.035) per env + joint target clip.
# Run on the Ubuntu laptop from ~/baekgu-repo after extracting experiments to /tmp/g:
#   nohup bash /tmp/g/experiments/gait-c018/run_retrain8.sh > ~/retrain8.log 2>&1 &
set -euo pipefail
cd ~/baekgu-repo
G=/tmp/g/experiments/gait-c018
E=/tmp/g/experiments/servo-c018/eval_walk_load.py
D=~/BAEKGU/logs/retrain8_2026-12-24
mkdir -p "$D"
echo "== setup $(date +%H:%M)"
python3 $G/apply_servo_profile.py --accel 0
python3 $G/apply_joint_range.py
python3 $G/apply_armature.py --armature 0.018
python3 $G/apply_armature_random.py --lo 0.003 --hi 0.035
"$LAB/isaaclab.sh" -p $G/check_action_offset.py --headless 2>&1 | grep -q OFFSET_OK || { echo "OFFSET check failed"; exit 1; }
echo OFFSET_OK
echo "== teacher $(date +%H:%M)"
"$LAB/isaaclab.sh" -p isaac_lab/train.py --headless --max_iterations 1500 > "$D/teacher.log" 2>&1
T=$(ls -td isaac_lab/runs/yertle_flat/*/ | head -1)
grep -q "randomize_joint_parameters" "$T/params/env.yaml" && echo "T8 $T (armature event in env.yaml)" || { echo "armature event missing in $T"; exit 1; }
echo "== distill $(date +%H:%M)"
"$LAB/isaaclab.sh" -p isaac_lab/distill.py --headless --teacher "${T}model_1499.pt" > "$D/distill.log" 2>&1
S=$(ls -td isaac_lab/runs/yertle_flat_distill/*/ | head -1)model_299.pt
echo "S8 $S"
echo "== evals $(date +%H:%M)"
for J in 0 0.009 0.018 0.028; do for A in 40 30.5; do
  "$LAB/isaaclab.sh" -p $E --headless --student --checkpoint "$S" --linkage isaac_lab/linkage_D2.csv --extra_mass 0.15 \
    --armature $J --accel $A --link_profile --delay_min 2 --delay_max 3 > "$D/s8_j${J}_a${A}.log" 2>&1
done; done
"$LAB/isaaclab.sh" -p $E --headless --student --checkpoint "$S" --linkage isaac_lab/linkage_D2.csv --extra_mass 0.15 \
  --armature 0.018 --accel 40 --link_profile --delay_min 2 --delay_max 3 --shoulder_mass > "$D/s8_shoulder.log" 2>&1
bash ~/BAEKGU/backup.sh | tail -1
echo "RETRAIN8_DONE $(date +%H:%M)"
