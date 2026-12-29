#!/bin/bash
# Standing with a fixed pose or left to the policy, then 3 robots, then a short training to see the GPU memory.
#   bash isaac_lab/swarm/run_ubuntu.sh        Simulation only. Changes nothing in the repository. Needs $LAB (Isaac Lab folder).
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
  grep -E "^(command|[+-][0-9]\.|falls,|rule,|MAPPO,|trained|SWARM_)" "$OUT/$name.log"
  grep -q "^SWARM_" "$OUT/$name.log" || { echo "no result, last lines:"; tail -25 "$OUT/$name.log"; }
  echo "GPU memory, largest: $(tail -n +$((before + 1)) "$OUT/gpu.txt" | sort -n | tail -1) MiB"
}
run stand_policy check --stand policy --num_envs 64 --eval_seeds 101 102
run stand_hold check --stand hold --num_envs 64 --eval_seeds 101 102
run three_hold check --stand hold --robots 3 --num_envs 64 --eval_seeds 101 102
run train_smoke train --stand hold --robots 3 --num_envs 512 --steps 320
echo "ALL_DONE $OUT"
