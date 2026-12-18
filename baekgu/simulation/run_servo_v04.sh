#!/usr/bin/env bash
set -euo pipefail
CODE="$(cd "$(dirname "$0")/../.." && pwd)"
LAB="${LAB:-$HOME/nvidia_dli/IsaacLab}"
USD="$(realpath "$1")"
OUT="$(realpath -m "$2")"
MODE="${3:-baseline}"
[[ -f "$USD" && ! -e "$OUT" && "$OUT" != "$CODE" && "$OUT" != "$CODE/"* ]]
mkdir -p "$OUT"
cd "$LAB"
run() {
  local motor="$1" mode="$2" controller="$3" name="$1_$2_$3"
  echo "START $name"
  timeout --signal=INT --kill-after=30s 300s ./isaaclab.sh -p "$CODE/baekgu/simulation/servo_screen_v04.py" --usd "$USD" --out "$OUT/$name" --motor "$motor" --mode "$mode" --controller "$controller" --headless 2>&1 | tee "$OUT/$name.log" || { echo "STOP $name: process failed or timed out"; return 1; }
  python3 - "$OUT/$name/summary.json" <<'PY'
import json,sys
with open(sys.argv[1]) as f: d=json.load(f)
assert d["status"]=="PASS",d
assert d["samples"]==(round(19/d["dt"]) if d["mode"]=="joints" else round(30/d["dt"]))
print("PASS_GATE",sys.argv[1])
PY
}
case "$MODE" in
baseline) run baseline joints implicit; run baseline stand implicit;;
compare) run baseline joints implicit; run baseline stand implicit
for motor in spt st3215 xl430 td8320; do run "$motor" joints implicit; run "$motor" stand implicit; done;;
explicit) run baseline joints explicit;;
*) echo "Unknown mode"; exit 2;;
esac
