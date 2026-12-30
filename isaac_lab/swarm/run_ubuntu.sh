#!/bin/bash
# Standing with a fixed pose or left to the policy, then 3 robots, then a short training to see the GPU memory.
#   bash isaac_lab/swarm/run_ubuntu.sh
#   bash isaac_lab/swarm/run_ubuntu.sh train  Three robots: MAPPO and IPPO, two training seeds each. JOBS="MAPPO_0" for one.
#   bash isaac_lab/swarm/run_ubuntu.sh falls  Three robots, tuned rule: switch off one disturbance after the other and count falls.
#   bash isaac_lab/swarm/run_ubuntu.sh tune   Three robots: gains of the rule with walking robots, then its result on the seeds of train.
# Simulation only. Changes nothing in the repository. Needs $LAB (Isaac Lab folder).
cd "$(dirname "${BASH_SOURCE[0]}")/../.." || exit 1
export OMNI_KIT_ACCEPT_EULA=YES
LAB="${LAB:-$HOME/nvidia_dli/IsaacLab}"; POLICY="${POLICY:-$HOME/policy_mjlab4}"; USD="${USD:-$HOME/baekgu-repo/simulation/usd/yertle.usd}"
OUT="${OUT:-$HOME/BAEKGU/logs/swarm_$(date +%Y%m%d_%H%M%S)}"
[ -x "$LAB/isaaclab.sh" ] || { echo "LAB is not the Isaac Lab folder"; exit 1; }
mkdir -p "$OUT"
nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits -l 2 > "$OUT/gpu.txt" & GPU=$!
trap 'kill $GPU 2>/dev/null' EXIT
echo "commit $(git rev-parse --short HEAD)"
run() {
  name=$1; shift
  echo "== $name"
  before=$(wc -l < "$OUT/gpu.txt")
  "$LAB/isaaclab.sh" -p isaac_lab/swarm/run_isaac.py "$@" --headless --policy "$POLICY" --usd "$USD" --out "$OUT/$name" > "$OUT/$name.log" 2>&1
  grep -E "^(command|[+-][0-9]\.|falls,|rule|MAPPO,|IPPO,|trained|causes|tune|SWARM_)" "$OUT/$name.log"
  grep -q "^SWARM_" "$OUT/$name.log" || { echo "no result, last lines:"; tail -25 "$OUT/$name.log"; }
  echo "GPU memory, largest: $(tail -n +$((before + 1)) "$OUT/gpu.txt" | sort -n | tail -1) MiB"
}
if [ "$1" = train ]; then
  # one after the other on one GPU; two evaluation seeds nobody trained or tuned on
  for job in ${JOBS:-MAPPO_0 MAPPO_1 IPPO_0 IPPO_1}; do
    run "$job" train --stand hold --robots 3 --num_envs "${ENVS:-512}" --steps "${STEPS:-6400}" --algorithm "${job%_*}" --seed "${job#*_}" --eval_seeds 201 202
  done
elif [ "$1" = tune ]; then
  run tune tune --robots 3 --num_envs 512 --eval_seeds 201 202
elif [ "$1" = falls ]; then
  F=(falls --robots 3 --num_envs 256 --eval_seeds 301)
  run all_on "${F[@]}"
  for x in zero strength delay accel sensor pairs; do run "no_$x" "${F[@]}" --off $x; done
  run all_off "${F[@]}" --off zero strength delay accel sensor pairs
  run old_range "${F[@]}" --leg old
else
  run stand_policy check --stand policy --num_envs 64 --eval_seeds 101 102
  run stand_hold check --stand hold --num_envs 64 --eval_seeds 101 102
  run three_hold check --stand hold --robots 3 --num_envs 64 --eval_seeds 101 102
  run train_smoke train --stand hold --robots 3 --num_envs 512 --steps 320
fi
echo "ALL_DONE $OUT"
