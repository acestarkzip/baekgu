#!/bin/bash
# Three walking robots cross under the C++ swarm controller, in Isaac Lab. Simulation only, one GPU job at a time.
#   bash isaac_lab/swarm/run_crossing.sh smoke    2 worlds: does the connection work? Look at this one first.
#   bash isaac_lab/swarm/run_crossing.sh          smoke, then 64 worlds with the new controller and with the CBF, then a video
# Needs $LAB (Isaac Lab folder), g++, and the private walking policy. Writes only to $OUT and the temporary folder.
cd "$(dirname "${BASH_SOURCE[0]}")/../.." || exit 1
export OMNI_KIT_ACCEPT_EULA=YES
LAB="${LAB:-$HOME/nvidia_dli/IsaacLab}"; POLICY="${POLICY:-$HOME/policy_mjlab4}"; USD="${USD:-$HOME/baekgu-repo/simulation/usd/yertle.usd}"
OUT="${OUT:-$HOME/BAEKGU/logs/crossing_$(date +%Y%m%d_%H%M%S)}"
[ -x "$LAB/isaaclab.sh" ] || { echo "LAB is not the Isaac Lab folder"; exit 1; }
if nvidia-smi --query-compute-apps=pid,name --format=csv,noheader | grep -qi python; then echo "another GPU job is running"; exit 1; fi
mkdir -p "$OUT"; echo "commit $(git rev-parse --short HEAD)"
"$LAB/isaaclab.sh" -p isaac_lab/swarm/crossing.py build || exit 1
run() {
  name=$1; shift
  echo "== $name"
  "$LAB/isaaclab.sh" -p isaac_lab/swarm/crossing.py walk "$@" --headless --policy "$POLICY" --usd "$USD" --out "$OUT" > "$OUT/$name.log" 2>&1
  grep "^CROSSING " "$OUT/$name.log" || { echo "no result, last lines:"; tail -25 "$OUT/$name.log"; exit 1; }
}
run smoke --num_envs 2
[ "$1" = smoke ] && { echo "ALL_DONE $OUT"; exit 0; }
run brake --num_envs 64 --controller brake
run cbf --num_envs 64 --controller cbf
run video --num_envs 1 --controller brake --video
echo "ALL_DONE $OUT"
