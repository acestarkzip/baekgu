#!/usr/bin/env bash
# 영점 오차 크기별 넘어짐 시험. Isaac Lab 시뮬레이션만, 학습과 실물 명령 없음.
#   bash isaac_lab/swarm/run_zero_error.sh                      # 0 / 0.01 / 0.02 / 0.03 rad, 8단계
#   ZEROS="0.005 0.015" bash isaac_lab/swarm/run_zero_error.sh  # 다른 값
#   OUT=<이전 결과 폴더> bash isaac_lab/swarm/run_zero_error.sh  # 멈춘 곳부터 이어서
# 2026-12-30 결과: experiments/swarm-control/zero_error_20261230.md
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LAB="${LAB:-$HOME/nvidia_dli/IsaacLab}"
POLICY="${POLICY:-$HOME/policy_mjlab4}"
USD="${USD:-$HOME/baekgu-repo/simulation/usd/yertle.usd}"
ZEROS="${ZEROS:-0 0.01 0.02 0.03}"
OUT="${OUT:-$HOME/BAEKGU/logs/zero_sweep_$(date +%Y%m%d_%H%M)}"
export PYTHONDONTWRITEBYTECODE=1 OMNI_KIT_ACCEPT_EULA=YES
stop() { echo "중단: $*"; exit 1; }

[ -x "$LAB/isaaclab.sh" ] || stop "Isaac Lab 실행 파일이 없습니다: $LAB"
for z in $ZEROS; do [[ "$z" =~ ^0(\.[0-9]*[1-9])?$ ]] || stop "ZEROS 값이 잘못됐습니다: $z"; done
if pgrep -af '[r]un_isaac.py|[r]un_ubuntu.sh|[e]val_walk_load.py'; then stop '다른 학습이나 평가가 실행 중입니다.'; fi
FREE="$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1 | tr -d '[:space:]')"
[[ "$FREE" =~ ^[0-9]+$ ]] && [ "$FREE" -ge 6000 ] || stop "GPU 여유 메모리가 6,000 MiB보다 적거나 확인되지 않았습니다: $FREE"
printf '%s  %s\n' \
  6f2cca120617b896e6d1ec0241a086373509583601f2629f62b5f81d24e1c87e "$POLICY/policy.json" \
  faf1d0a77682ce79ce7016f07d8186584a1c9a17a23f6ccbc6e1e6fd177f15df "$POLICY/policy.npz" \
  a7b5e51ee083e4915bcf1d47f8ef57b0db4dfa0de5cf90465a2e4e2995fb2167 "$USD" | sha256sum -c - || stop '2026-12-30 시험과 다른 정책이나 USD입니다.'

mkdir -p "$OUT"
cd "$REPO"
git rev-parse HEAD > "$OUT/commit.txt"
git status --short > "$OUT/git_status.txt"
echo "결과 폴더: $OUT"
for z in $ZEROS; do
  for env_seed in 7 11; do
    name="zero_${z}_env${env_seed}"; log="$OUT/$name.log"
    if grep -qs '^SWARM_FALLS_DONE' "$log"; then echo "== $name 이미 완료"; continue; fi
    echo "== $name 시작 $(date +%T)"
    code=0
    timeout --signal=INT --kill-after=30s 2400s "$LAB/isaaclab.sh" -p isaac_lab/swarm/run_isaac.py falls --headless \
      --policy "$POLICY" --usd "$USD" --stand hold --robots 3 --num_envs 256 --seed "$env_seed" --eval_seeds 703 704 \
      --zero_range "$z" > "$log" 2>&1 || code=$?
    if [ "$code" -ne 0 ] || ! grep -q '^SWARM_FALLS_DONE' "$log" || [ "$(grep -c "^causes, seed .* zero $z rad" "$log" || true)" -ne 2 ]; then
      tail -n 30 "$log"
      echo "이어서 하기: OUT=$OUT bash $0"
      stop "$name 실패 (종료 코드 $code). 로그: $log"
    fi
    grep '^causes, seed ' "$log"
  done
done

python3 - "$OUT" <<'PY' | tee "$OUT/summary.txt"
import math
import re
import sys
from pathlib import Path

got = {}
for f in sorted(Path(sys.argv[1]).glob("zero_*_env*.log")):
    text = f.read_text(errors="replace")
    if "\nSWARM_FALLS_DONE" not in text:
        continue
    for z, k, n in re.findall(r"^causes, seed \d+, .*?zero (\S+) rad, .*?with a fall (\d+)/(\d+)", text, re.M):
        got.setdefault(float(z), []).append((int(k), int(n)))
print("\n영점 오차 (rad / 도)    넘어짐이 있던 세계       비율    95 % 구간      실행별")
for z, rows in sorted(got.items()):
    k, n = sum(r[0] for r in rows), sum(r[1] for r in rows)
    p, q = k / n, 1.96 ** 2 / n
    mid, half = (p + q / 2) / (1 + q), 1.96 / (1 + q) * math.sqrt(p * (1 - p) / n + q / (4 * n))
    print(f"±{z:<5g} / ±{math.degrees(z):.2f}°   {k:>12}/{n}   {100 * p:>8.1f} %   {100 * max(0, mid - half):.1f}~{100 * (mid + half):.1f} %   {' '.join(str(r[0]) for r in rows)}")
print("2026-12-30 값: ±0.03에서 241/1024, 영점 오차 끔에서 15/1024. 시뮬레이션이며 실물 NOT_RUN.")
PY
echo "ZERO_SWEEP_DONE $OUT"
