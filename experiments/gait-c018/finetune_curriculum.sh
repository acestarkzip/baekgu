#!/usr/bin/env bash
# Fine-tune the walking teacher of retrain #2 under a tightening servo acceleration limit, then distill.
# 2026-12-23. Why: trained from scratch with the measured limit (19.5 rad/s^2) the teacher never finds a
# gait (#3-#5), while #2 walks at >= 60 and collapses below ~45. Start where it walks and tighten.
# Needs in /tmp/g: apply_resume.py, apply_servo_profile.py, servo_model.py. Run from ~/baekgu-repo:
#   nohup bash /tmp/g/finetune_curriculum.sh > ~/finetune.log 2>&1 &
set -euo pipefail
: "${LAB:?set LAB to the Isaac Lab folder}"
STAGES="${STAGES:-60 45 30}"
ITERS="${ITERS:-300}"
P="${START:-isaac_lab/runs/yertle_flat/2026-12-22_08-23-47/model_1499.pt}"
test -f "$P" || { echo "start checkpoint not found: $P"; exit 1; }
python3 /tmp/g/apply_resume.py
for A in $STAGES; do
  python3 /tmp/g/apply_servo_profile.py --accel "$A"
  "$LAB"/isaaclab.sh -p isaac_lab/train.py --headless --task flat --max_iterations "$ITERS" --resume "$P"
  D=$(ls -td isaac_lab/runs/yertle_flat/*/ | head -1)
  P=${D}$(ls "$D" | grep '^model_' | sort -V | tail -1)
  echo "STAGE accel $A -> $P"
done
"$LAB"/isaaclab.sh -p isaac_lab/distill.py --headless --teacher "$P"
echo ALL_DONE
