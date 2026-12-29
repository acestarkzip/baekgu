#!/usr/bin/env bash
# Simulation-only sequential benchmark. Does not change any checkout or existing checkpoint.
set -euo pipefail

WORKTREE="$HOME/baekgu-swarm-eval-fc1df2e"
EXPECTED_COMMIT="fc1df2e09a30f7b94baf7bd0c0e7c4a695d3b092"
LAB="$HOME/nvidia_dli/IsaacLab"
POLICY="$HOME/policy_mjlab4"
USD="$HOME/baekgu-repo/simulation/usd/yertle.usd"

export PYTHONDONTWRITEBYTECODE=1
export OMNI_KIT_ACCEPT_EULA=YES

cd "$WORKTREE"
[ "$(git rev-parse HEAD)" = "$EXPECTED_COMMIT" ] || { echo '중단: 평가 코드 버전이 다릅니다.'; exit 1; }
[ -z "$(git status --porcelain)" ] || { echo '중단: 평가 작업 폴더에 변경 사항이 있습니다.'; exit 1; }
[ -x "$LAB/isaaclab.sh" ] || { echo '중단: Isaac Lab 실행 파일이 없습니다.'; exit 1; }

if pgrep -af '[r]un_isaac.py|[r]un_ubuntu.sh|[e]val_walk_load.py'; then
  echo '중단: 기존 학습 또는 평가가 실행 중입니다.'
  exit 1
fi
ACTIVE_GPU="$(nvidia-smi --query-compute-apps=pid --format=csv,noheader,nounits | tr -d '[:space:]')"
[ -z "$ACTIVE_GPU" ] || { echo "중단: GPU 계산 프로세스가 있습니다: $ACTIVE_GPU"; exit 1; }
AVAIL_KB="$(df -Pk "$HOME" | awk 'NR==2 {print $4}')"
[ "$AVAIL_KB" -ge 10485760 ] || { echo '중단: 저장 공간이 10GiB보다 적습니다.'; exit 1; }

printf '%s  %s\n' \
  '6f2cca120617b896e6d1ec0241a086373509583601f2629f62b5f81d24e1c87e' "$POLICY/policy.json" \
  'faf1d0a77682ce79ce7016f07d8186584a1c9a17a23f6ccbc6e1e6fd177f15df' "$POLICY/policy.npz" \
  'a7b5e51ee083e4915bcf1d47f8ef57b0db4dfa0de5cf90465a2e4e2995fb2167' "$USD" | sha256sum -c -

OLD_MAPPO_0="$HOME/BAEKGU/logs/swarm_20261229_135100/MAPPO_0/run/checkpoints/agent_6400.pt"
OLD_MAPPO_1="$HOME/BAEKGU/logs/swarm_20261229_145949/MAPPO_1/run/checkpoints/agent_6400.pt"
OLD_IPPO_0="$HOME/BAEKGU/logs/swarm_ippo_tEnhzudU/IPPO_0/IPPO_0/run/checkpoints/agent_6400.pt"
OLD_IPPO_1="$HOME/BAEKGU/logs/swarm_ippo_tEnhzudU/IPPO_1/IPPO_1/run/checkpoints/agent_6400.pt"
for checkpoint in "$OLD_MAPPO_0" "$OLD_MAPPO_1" "$OLD_IPPO_0" "$OLD_IPPO_1"; do
  [ -s "$checkpoint" ] || { echo "중단: 이전 체크포인트를 찾지 못했습니다: $checkpoint"; exit 1; }
done

"$LAB/isaaclab.sh" -p -c 'import torch; assert torch.cuda.is_available(), "CUDA unavailable"; print("CUDA_OK:", torch.cuda.get_device_name(0))'

NOW="$(date +%s)"
TODAY="$(TZ=Asia/Seoul date +%F)"
DEADLINE="$(TZ=Asia/Seoul date -d "$TODAY 09:00:00" +%s)"
if [ "$NOW" -ge "$DEADLINE" ]; then
  DEADLINE="$(TZ=Asia/Seoul date -d "$TODAY 09:00:00 tomorrow" +%s)"
fi
CUTOFF=$((DEADLINE - 1800))
[ "$NOW" -lt "$CUTOFF" ] || { echo '중단: 오전 9시까지 새 작업을 시작할 시간이 부족합니다.'; exit 1; }

mkdir -p "$HOME/BAEKGU/logs"
NIGHT_ROOT="$(mktemp -d "$HOME/BAEKGU/logs/swarm_night_XXXXXXXX")"
echo "NIGHT_ROOT: $NIGHT_ROOT"
echo "마감: $(TZ=Asia/Seoul date -d "@$DEADLINE" '+%F %T %Z'); 30분 전부터 새 작업을 시작하지 않습니다."
printf '%s\n' "$EXPECTED_COMMIT" > "$NIGHT_ROOT/commit.txt"
sha256sum "$POLICY/policy.json" "$POLICY/policy.npz" "$USD" "$OLD_MAPPO_0" "$OLD_MAPPO_1" "$OLD_IPPO_0" "$OLD_IPPO_1" > "$NIGHT_ROOT/input_hashes.txt"
printf 'stage\tstatus\ttime_KST\n' > "$NIGHT_ROOT/status.tsv"
nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used,temperature.gpu,power.draw --format=csv -l 30 > "$NIGHT_ROOT/gpu.csv" 2>&1 &
MON_PID=$!
trap 'kill "$MON_PID" 2>/dev/null || true' EXIT

start_stage() {
  local name="$1" now remaining
  now="$(date +%s)"
  if [ "$now" -ge "$CUTOFF" ]; then
    echo "NIGHT_TIME_LIMIT_REACHED: $NIGHT_ROOT"
    echo '마감이 가까워져 다음 작업을 시작하지 않았습니다. 저장된 결과를 보존합니다.'
    exit 0
  fi
  remaining=$((DEADLINE - now))
  STAGE_SECONDS=$((remaining < 2400 ? remaining : 2400))
  printf '%s\tSTART\t%s\n' "$name" "$(TZ=Asia/Seoul date '+%F %T')" >> "$NIGHT_ROOT/status.tsv"
  echo "===== $name 시작 · $(TZ=Asia/Seoul date '+%F %T %Z') ====="
}
finish_stage() {
  printf '%s\tDONE\t%s\n' "$1" "$(TZ=Asia/Seoul date '+%F %T')" >> "$NIGHT_ROOT/status.tsv"
}
fail_stage() {
  local name="$1" logfile="$2" code="$3"
  printf '%s\tERROR_%s\t%s\n' "$name" "$code" "$(TZ=Asia/Seoul date '+%F %T')" >> "$NIGHT_ROOT/status.tsv"
  echo "NIGHT_STOPPED: $name exit=$code"
  echo "로그: $logfile"
  tail -n 35 "$logfile" || true
  exit 1
}

evaluate() {
  local label="$1" algorithm="$2" checkpoint="$3" env_seed="$4" stage out log code
  stage="eval_${label}_env${env_seed}"
  out="$NIGHT_ROOT/$stage"
  log="$NIGHT_ROOT/$stage.log"
  start_stage "$stage"
  if timeout --signal=INT --kill-after=30s "${STAGE_SECONDS}s" \
      "$LAB/isaaclab.sh" -p isaac_lab/swarm/run_isaac.py eval \
      --headless --policy "$POLICY" --usd "$USD" --checkpoint "$checkpoint" \
      --algorithm "$algorithm" --out "$out" --stand hold --robots 3 \
      --num_envs 256 --seed "$env_seed" --eval_seeds 701 702 \
      --eval_rule_gains 0.8 0.5 0.0 0.5 --episode_details > "$log" 2>&1; then
    :
  else
    code=$?
    fail_stage "$stage" "$log" "$code"
  fi
  if ! grep -q '^SWARM_EVAL_DONE' "$log" || [ ! -s "$out/result.json" ]; then
    fail_stage "$stage" "$log" 'missing-result'
  fi
  if ! python3 - "$out/result.json" "$algorithm" <<'PY'
import json
import sys
from pathlib import Path

data = json.loads(Path(sys.argv[1]).read_text())
rows, episodes = data.get("rows", []), data.get("episodes", [])
expected = {"rule", "rule tuned", "rule Isaac", sys.argv[2]}
controllers = {row.get("controller") for row in rows}
if len(rows) != 16 or len(episodes) != 4096 or controllers != expected:
    raise SystemExit(f"결과 구조 오류: rows={len(rows)}, episodes={len(episodes)}, controllers={controllers}")
print(f"RESULT_ROWS_OK: {len(rows)}개 집계, {len(episodes)}개 에피소드")
PY
  then
    fail_stage "$stage" "$log" 'invalid-result'
  fi
  grep -E '^(rule|MAPPO,|IPPO,|SWARM_EVAL_DONE)' "$log" || true
  finish_stage "$stage"
}

evaluate_existing() {
  # Establish a common reference on the same 701/702 evaluation seeds.
  for JOB in MAPPO_0 MAPPO_1 IPPO_0 IPPO_1; do
    case "$JOB" in
      MAPPO_0) CHECKPOINT="$OLD_MAPPO_0" ;;
      MAPPO_1) CHECKPOINT="$OLD_MAPPO_1" ;;
      IPPO_0) CHECKPOINT="$OLD_IPPO_0" ;;
      IPPO_1) CHECKPOINT="$OLD_IPPO_1" ;;
    esac
    for ENV_SEED in 7 11; do evaluate "$JOB" "${JOB%_*}" "$CHECKPOINT" "$ENV_SEED"; done
  done
}

# Interleave algorithms so both get results if the deadline arrives early.
for TRAIN_SEED in 2 3 4 5 6 7; do
  for ALG in MAPPO IPPO; do
    JOB="${ALG}_${TRAIN_SEED}"
    STAGE="train_$JOB"
    TRAIN_DIR="$NIGHT_ROOT/$STAGE"
    TRAIN_LOG="$NIGHT_ROOT/$STAGE.log"
    start_stage "$STAGE"
    if timeout --signal=INT --kill-after=30s "${STAGE_SECONDS}s" \
        "$LAB/isaaclab.sh" -p isaac_lab/swarm/run_isaac.py train \
        --headless --policy "$POLICY" --usd "$USD" --out "$TRAIN_DIR" \
        --stand hold --robots 3 --num_envs 512 --steps 6400 \
        --algorithm "$ALG" --seed "$TRAIN_SEED" --eval_seeds 201 202 > "$TRAIN_LOG" 2>&1; then
      :
    else
      code=$?
      fail_stage "$STAGE" "$TRAIN_LOG" "$code"
    fi
    CHECKPOINT="$TRAIN_DIR/run/checkpoints/agent_6400.pt"
    if ! grep -q '^SWARM_TRAIN_DONE' "$TRAIN_LOG" || [ ! -s "$CHECKPOINT" ] || [ ! -s "$TRAIN_DIR/result.json" ]; then
      fail_stage "$STAGE" "$TRAIN_LOG" 'missing-result'
    fi
    sha256sum "$CHECKPOINT" >> "$NIGHT_ROOT/checkpoint_hashes.txt"
    grep -E '^(trained |MAPPO,|IPPO,|SWARM_TRAIN_DONE)' "$TRAIN_LOG" || true
    finish_stage "$STAGE"
    for ENV_SEED in 7 11; do evaluate "$JOB" "$ALG" "$CHECKPOINT" "$ENV_SEED"; done
  done
  # Start with new training, then evaluate the existing reference early enough
  # that a partial overnight run remains comparable.
  if [ "$TRAIN_SEED" = 2 ]; then evaluate_existing; fi
done

echo "ALL_NIGHT_RUNS_DONE: $NIGHT_ROOT"
