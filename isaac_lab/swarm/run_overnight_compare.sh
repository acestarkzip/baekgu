#!/usr/bin/env bash
# Simulation-only sequential benchmark. Does not change any checkout or existing checkpoint.
set -euo pipefail

WORKTREE="$HOME/baekgu-swarm-eval-fc1df2e"
EXPECTED_COMMIT="fc1df2e09a30f7b94baf7bd0c0e7c4a695d3b092"
LAB="$HOME/nvidia_dli/IsaacLab"
POLICY="$HOME/policy_mjlab4"
USD="$HOME/baekgu-repo/simulation/usd/yertle.usd"
WALK_REPO="$HOME/baekgu-repo"
WALK_EVAL="$HOME/BAEKGU/eval_c20b9e8/experiments/servo-c018/eval_walk_load.py"
WALK_LINK="$WALK_REPO/isaac_lab/linkage_D2.csv"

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
ALLOW_RUSTDESK_PID="${BAEKGU_ALLOW_RUSTDESK_PID:-}"
if [ -n "$ALLOW_RUSTDESK_PID" ] && [[ ! "$ALLOW_RUSTDESK_PID" =~ ^[0-9]+$ ]]; then
  echo '중단: 허용할 RustDesk PID가 올바르지 않습니다.'
  exit 1
fi
GPU_PIDS="$(nvidia-smi --query-compute-apps=pid --format=csv,noheader,nounits)"
ACTIVE_GPU=""
for gpu_pid in $GPU_PIDS; do
  gpu_exe="$(readlink -f "/proc/$gpu_pid/exe" 2>/dev/null || true)"
  if [ "$gpu_pid" = "$ALLOW_RUSTDESK_PID" ] && [ "$gpu_exe" = '/usr/share/rustdesk/rustdesk' ]; then
    echo "GPU_ALLOWLISTED: RustDesk PID $gpu_pid"
  else
    ACTIVE_GPU="${ACTIVE_GPU}${gpu_pid} "
  fi
done
[ -z "$ACTIVE_GPU" ] || { echo "중단: 다른 GPU 계산 프로세스가 있습니다: $ACTIVE_GPU"; exit 1; }
FREE_GPU_MB="$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | tr -d '[:space:]')"
if [[ ! "$FREE_GPU_MB" =~ ^[0-9]+$ ]] || [ "$FREE_GPU_MB" -lt 6000 ]; then
  echo "중단: GPU 여유 메모리가 부족하거나 확인되지 않았습니다: $FREE_GPU_MB MiB"
  exit 1
fi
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
git -C "$WALK_REPO" status --short > "$NIGHT_ROOT/walk_repo_status.txt"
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

diagnose_falls() {
  # "pairs off" is an older model for diagnosis, not a recommended servo.
  local condition env_seed stage out log code
  for condition in all_on zero pairs delay; do
    for env_seed in 7 11; do
      stage="falls_${condition}_env${env_seed}"
      out="$NIGHT_ROOT/$stage"
      log="$NIGHT_ROOT/$stage.log"
      start_stage "$stage"
      local -a off_args=()
      if [ "$condition" != all_on ]; then off_args=(--off "$condition"); fi
      if timeout --signal=INT --kill-after=30s "${STAGE_SECONDS}s" \
          "$LAB/isaaclab.sh" -p isaac_lab/swarm/run_isaac.py falls \
          --headless --policy "$POLICY" --usd "$USD" --out "$out" --stand hold \
          --robots 3 --num_envs 256 --seed "$env_seed" --eval_seeds 703 704 \
          "${off_args[@]}" > "$log" 2>&1; then
        :
      else
        code=$?
        fail_stage "$stage" "$log" "$code"
      fi
      if ! grep -q '^SWARM_FALLS_DONE' "$log" || [ ! -s "$out/result.json" ] || [ "$(grep -c '^causes, seed ' "$log" || true)" -ne 2 ]; then
        fail_stage "$stage" "$log" 'missing-fall-summary'
      fi
      grep -E '^(causes, seed |SWARM_FALLS_DONE)' "$log" || true
      finish_stage "$stage"
    done
  done
}

evaluate_single_walk() {
  # This user-owned evaluator imports a dirty local repo. Only run it when all
  # previously reported inputs match; otherwise skip without changing files.
  local seed stage log csv code
  if [ ! -f "$WALK_EVAL" ] || [ ! -f "$WALK_LINK" ]; then
    echo 'WALK_SKIPPED: 이전 단일 보행 평가 파일이 없습니다.'
    return
  fi
  if [ -n "${BAEKGU_USD_PATH:-}" ] && [ "$BAEKGU_USD_PATH" != "$USD" ]; then
    echo 'WALK_SKIPPED: USD 환경 변수가 기존 평가와 다릅니다.'
    return
  fi
  if ! printf '%s  %s\n' \
      '2365511f838271466fa8382bea6963a4db79f43d9fe7cd7477dab4f67f89425c' "$WALK_REPO/isaac_lab/flat_env_cfg.py" \
      '3330f1eb9048c3639e5464be9d43e0485286d66504cda57f7ed71f67657f87e8' "$WALK_REPO/isaac_lab/yertle_cfg.py" \
      '04d588f79afd5cc507ada68381ba5b70928920737757ad6864a3a0bd8de28818' "$WALK_REPO/isaac_lab/gait_prior.py" \
      '13ec7b96dd63fafec347d62ea3f1d86c22a6ec817af50f8698cb02ded59377a1' "$WALK_REPO/isaac_lab/servo_model.py" \
      'dc602c09ae1ba77c323889219b1b4a83151b9b70c9ab9ff0ee3b7aaddc978153' "$WALK_LINK" \
      '5bd68bd28ddc04cce2b87020d0061f61f03777d1161bbfb0859ada8f6835b961' "$WALK_REPO/simulation/yertle.urdf" | sha256sum -c -; then
    echo 'WALK_SKIPPED: 단일 보행 설정이 이전 확인 시점과 다릅니다.'
    return
  fi
  sha256sum "$WALK_EVAL" "$WALK_LINK" > "$NIGHT_ROOT/walk_input_hashes.txt"
  for seed in 710 711 712; do
    stage="walk_policy_mjlab4_seed${seed}"
    log="$NIGHT_ROOT/$stage.log"
    csv="$NIGHT_ROOT/$stage.csv"
    start_stage "$stage"
    if (cd "$WALK_REPO" && timeout --signal=INT --kill-after=30s "${STAGE_SECONDS}s" \
        "$LAB/isaaclab.sh" -p "$WALK_EVAL" --headless --policy "$POLICY" \
        --num_envs 64 --seconds 10 --seed "$seed" --servo_pairs --linkage "$WALK_LINK" \
        --extra_mass 0.15 --accel 40 --link_profile --delay_min 2 --delay_max 3 --label "$stage" --csv "$csv") > "$log" 2>&1; then
      :
    else
      code=$?
      fail_stage "$stage" "$log" "$code"
    fi
    # 2026-12-30: this ran with the acceleration limit off (--accel 0) and gave 293 falls instead of 16.
    if ! grep -q '^servo profile: accel 40.0 rad/s^2, knee limits on the servo side, delay 2-3 steps' "$log"; then
      fail_stage "$stage" "$log" 'wrong-servo-profile'
    fi
    if ! python3 - "$csv" <<'PY'
import csv
import sys
from pathlib import Path

with Path(sys.argv[1]).open(newline="") as stream:
    rows = list(csv.DictReader(stream))
if len(rows) != 36 or {r.get("case") for r in rows} != {"stop", "forward", "backward", "left", "right", "turn"}:
    raise SystemExit(f"단일 보행 결과 구조 확인 필요: {len(rows)} rows")
print(f"WALK_ROWS_OK: {len(rows)}")
PY
    then
      fail_stage "$stage" "$log" 'invalid-walk-csv'
    fi
    finish_stage "$stage"
  done
}

train_and_evaluate() {
  local alg="$1" seed="$2" condition="$3" job stage train_dir train_log checkpoint code env_seed
  local -a off_args=()
  job="${alg}_${seed}_${condition}"
  stage="train_$job"
  train_dir="$NIGHT_ROOT/$stage"
  train_log="$NIGHT_ROOT/$stage.log"
  if [ "$condition" != all_on ]; then off_args=(--off "$condition"); fi
  start_stage "$stage"
  if timeout --signal=INT --kill-after=30s "${STAGE_SECONDS}s" \
      "$LAB/isaaclab.sh" -p isaac_lab/swarm/run_isaac.py train \
      --headless --policy "$POLICY" --usd "$USD" --out "$train_dir" \
      --stand hold --robots 3 --num_envs 512 --steps 6400 \
      --algorithm "$alg" --seed "$seed" --eval_seeds 201 202 \
      "${off_args[@]}" > "$train_log" 2>&1; then
    :
  else
    code=$?
    fail_stage "$stage" "$train_log" "$code"
  fi
  checkpoint="$train_dir/run/checkpoints/agent_6400.pt"
  if ! grep -q '^SWARM_TRAIN_DONE' "$train_log" || [ ! -s "$checkpoint" ] || [ ! -s "$train_dir/result.json" ]; then
    fail_stage "$stage" "$train_log" 'missing-result'
  fi
  if ! python3 - "$train_dir/result.json" "$alg" "$seed" "$condition" <<'PY'
import json
import sys
from pathlib import Path

data = json.loads(Path(sys.argv[1]).read_text())
args = data.get("args", {})
expected_off = [] if sys.argv[4] == "all_on" else [sys.argv[4]]
if args.get("algorithm") != sys.argv[2] or args.get("seed") != int(sys.argv[3]) or args.get("off") != expected_off:
    raise SystemExit(f"학습 설정 불일치: {args}")
print("TRAIN_CONFIG_OK:", args["algorithm"], args["seed"], args["off"])
PY
  then
    fail_stage "$stage" "$train_log" 'invalid-train-config'
  fi
  sha256sum "$checkpoint" >> "$NIGHT_ROOT/checkpoint_hashes.txt"
  grep -E '^(trained |MAPPO,|IPPO,|SWARM_TRAIN_DONE)' "$train_log" || true
  finish_stage "$stage"
  # Every policy, including ablations, is assessed under the full default
  # disturbance model: the simplified training settings do not carry over.
  for env_seed in 7 11; do evaluate "$job" "$alg" "$checkpoint" "$env_seed"; done
}

# Start both algorithms with realistic-model defaults, then establish the
# existing references and run the independent gait/actuator diagnostics.
for ALG in MAPPO IPPO; do train_and_evaluate "$ALG" 2 all_on; done
evaluate_existing
diagnose_falls
evaluate_single_walk
for ALG in MAPPO IPPO; do train_and_evaluate "$ALG" 3 all_on; done

# Controlled training ablations, not new missions or physically validated
# settings. Evaluation above keeps all default disturbances enabled.
for CONDITION in zero delay; do
  for TRAIN_SEED in 2 3; do
    for ALG in MAPPO IPPO; do train_and_evaluate "$ALG" "$TRAIN_SEED" "$CONDITION"; done
  done
done

echo "ALL_NIGHT_RUNS_DONE: $NIGHT_ROOT"
