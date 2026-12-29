#!/usr/bin/env bash
# Simulation-only sequential benchmark. Does not change any checkout or existing checkpoint.
set -euo pipefail

NIGHT_PROFILE="${1:-help}"
if [ "$#" -gt 1 ]; then echo '인자는 프로필 하나만 지정하세요.' >&2; exit 2; fi
if [ "$NIGHT_PROFILE" = help ] || [ "$NIGHT_PROFILE" = --help ] || [ "$NIGHT_PROFILE" = list ]; then
  cat <<'EOF'
사용법: bash night_profiles.sh PROFILE
  tracking     기존 가상 일렬 추종 MAPPO/IPPO 새 시드 학습 및 평가
  ablation     기본·영점 오차 제외·지연 고정 조건 학습 및 기본 조건 평가
  diagnostics  서보 조건별 넘어짐 진단 및 조건이 맞으면 단일 보행 평가 (학습 없음)
  full         기존 야간 계획 전체 (이전 체크포인트 4개 필요)

  BAEKGU_NIGHT_SEEDS="4 5"              tracking/ablation 학습 시드 (기본 4 5)
  BAEKGU_NIGHT_EVAL_SEEDS="701 702"     정책 평가 시드 2개 (기본 701 702)
  BAEKGU_NIGHT_UNTIL="YYYY-MM-DD HH:MM" 서울 시간 마감 (기본 다음 09:00)
  BAEKGU_ALLOW_RUSTDESK_PID=123         확인된 RustDesk PID만 선택적으로 허용
  BAEKGU_NIGHT_ALLOW_REPEAT=1           완료된 학습 설정을 의도적으로 재실행
집결·분산·구역 임무는 아직 구현되지 않아 실행 목록에 없습니다.
EOF
  exit 0
fi
case "$NIGHT_PROFILE" in tracking|ablation|diagnostics|full) ;; *) echo "알 수 없는 프로필: $NIGHT_PROFILE" >&2; exit 2;; esac
read -r -a PROFILE_SEEDS <<< "${BAEKGU_NIGHT_SEEDS:-4 5}"
read -r -a EVAL_SEEDS <<< "${BAEKGU_NIGHT_EVAL_SEEDS:-701 702}"
if [ "${#PROFILE_SEEDS[@]}" -lt 1 ] || [ "${#PROFILE_SEEDS[@]}" -gt 16 ] || [ "${#EVAL_SEEDS[@]}" -ne 2 ]; then
  echo '학습 시드는 1~16개, 평가 시드는 정확히 2개를 지정하세요.' >&2; exit 2
fi
for input_seed in "${PROFILE_SEEDS[@]}" "${EVAL_SEEDS[@]}"; do
  if [[ ! "$input_seed" =~ ^(0|[1-9][0-9]{0,5})$ ]]; then
    echo "시드는 0~999999의 정수여야 합니다: $input_seed" >&2; exit 2
  fi
done
if [ "$(printf '%s\n' "${PROFILE_SEEDS[@]}" | sort -u | wc -l)" -ne "${#PROFILE_SEEDS[@]}" ] || [ "${EVAL_SEEDS[0]}" = "${EVAL_SEEDS[1]}" ]; then
  echo '동일한 목록에 중복 시드를 지정할 수 없습니다.' >&2; exit 2
fi
if [ "$NIGHT_PROFILE" = full ]; then
  if [ -n "${BAEKGU_NIGHT_SEEDS:-}" ]; then
    echo 'full 프로필은 기존 계획대로 학습 시드 2와 3을 사용합니다.' >&2; exit 2
  fi
  PROFILE_SEEDS=(2 3)
elif [ "$NIGHT_PROFILE" = diagnostics ]; then
  PROFILE_SEEDS=()
fi

WORKTREE="${BAEKGU_NIGHT_WORKTREE:-$HOME/baekgu-swarm-eval-fc1df2e}"
EXPECTED_COMMIT="fc1df2e09a30f7b94baf7bd0c0e7c4a695d3b092"
LAB="${BAEKGU_NIGHT_LAB:-$HOME/nvidia_dli/IsaacLab}"
POLICY="${BAEKGU_NIGHT_POLICY:-$HOME/policy_mjlab4}"
USD="${BAEKGU_NIGHT_USD:-$HOME/baekgu-repo/simulation/usd/yertle.usd}"
POLICY_JSON_SHA="${BAEKGU_NIGHT_POLICY_JSON_SHA:-6f2cca120617b896e6d1ec0241a086373509583601f2629f62b5f81d24e1c87e}"
POLICY_NPZ_SHA="${BAEKGU_NIGHT_POLICY_NPZ_SHA:-faf1d0a77682ce79ce7016f07d8186584a1c9a17a23f6ccbc6e1e6fd177f15df}"
USD_SHA="${BAEKGU_NIGHT_USD_SHA:-a7b5e51ee083e4915bcf1d47f8ef57b0db4dfa0de5cf90465a2e4e2995fb2167}"
for digest in "$POLICY_JSON_SHA" "$POLICY_NPZ_SHA" "$USD_SHA"; do
  if [[ ! "$digest" =~ ^[0-9a-fA-F]{64}$ ]]; then
    echo '중단: 입력 해시는 64자리 SHA-256이어야 합니다.' >&2; exit 2
  fi
done
WALK_REPO="$HOME/baekgu-repo"
WALK_EVAL="$HOME/BAEKGU/eval_c20b9e8/experiments/servo-c018/eval_walk_load.py"
WALK_LINK="$WALK_REPO/isaac_lab/linkage_D2.csv"

export PYTHONDONTWRITEBYTECODE=1
export OMNI_KIT_ACCEPT_EULA=YES

cd "$WORKTREE"
[ "$(git rev-parse HEAD)" = "$EXPECTED_COMMIT" ] || { echo '중단: 평가 코드 버전이 다릅니다.'; exit 1; }
[ -z "$(git status --porcelain)" ] || { echo '중단: 평가 작업 폴더에 변경 사항이 있습니다.'; exit 1; }
[ -x "$LAB/isaaclab.sh" ] || { echo '중단: Isaac Lab 실행 파일이 없습니다.'; exit 1; }

command -v flock >/dev/null || { echo '중단: flock 실행 파일이 없습니다.'; exit 1; }
mkdir -p "$HOME/BAEKGU/logs"
exec 9>> "$HOME/BAEKGU/logs/.baekgu_night_profiles.lock"
if ! flock -n 9; then
  echo '중단: 다른 야간 프로필이 이미 실행 중입니다.'; exit 1
fi
if pgrep -af '[r]un_overnight_compare.sh|[r]un_isaac.py|[r]un_ubuntu.sh|[e]val_walk_load.py'; then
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
  "$POLICY_JSON_SHA" "$POLICY/policy.json" \
  "$POLICY_NPZ_SHA" "$POLICY/policy.npz" \
  "$USD_SHA" "$USD" | sha256sum -c -

OLD_MAPPO_0="$HOME/BAEKGU/logs/swarm_20261229_135100/MAPPO_0/run/checkpoints/agent_6400.pt"
OLD_MAPPO_1="$HOME/BAEKGU/logs/swarm_20261229_145949/MAPPO_1/run/checkpoints/agent_6400.pt"
OLD_IPPO_0="$HOME/BAEKGU/logs/swarm_ippo_tEnhzudU/IPPO_0/IPPO_0/run/checkpoints/agent_6400.pt"
OLD_IPPO_1="$HOME/BAEKGU/logs/swarm_ippo_tEnhzudU/IPPO_1/IPPO_1/run/checkpoints/agent_6400.pt"
if [ "$NIGHT_PROFILE" = full ]; then
  for checkpoint in "$OLD_MAPPO_0" "$OLD_MAPPO_1" "$OLD_IPPO_0" "$OLD_IPPO_1"; do
    [ -s "$checkpoint" ] || { echo "중단: 이전 체크포인트를 찾지 못했습니다: $checkpoint"; exit 1; }
  done
fi

# Refuse known repeated training by default; old unindexed runs are not scanned.
if [ "${BAEKGU_NIGHT_ALLOW_REPEAT:-0}" != 0 ] && [ "${BAEKGU_NIGHT_ALLOW_REPEAT:-0}" != 1 ]; then
  echo 'BAEKGU_NIGHT_ALLOW_REPEAT는 0 또는 1이어야 합니다.' >&2; exit 2
fi
if [ "$NIGHT_PROFILE" != diagnostics ] && [ "${BAEKGU_NIGHT_ALLOW_REPEAT:-0}" != 1 ]; then
  shopt -s nullglob
  STATUS_FILES=("$HOME/BAEKGU/logs"/swarm_night_*/status.tsv)
  shopt -u nullglob
  CONDITIONS=(all_on)
  if [ "$NIGHT_PROFILE" = ablation ] || [ "$NIGHT_PROFILE" = full ]; then CONDITIONS=(all_on zero delay); fi
  if [ "${#STATUS_FILES[@]}" -gt 0 ]; then
    for prev_condition in "${CONDITIONS[@]}"; do
      for prev_seed in "${PROFILE_SEEDS[@]}"; do
        for prev_alg in MAPPO IPPO; do
          prev_stage="train_${prev_alg}_${prev_seed}_${prev_condition}"
          prev_file="$(awk -F '\t' -v target="$prev_stage" '$1 == target && $2 == "DONE" {print FILENAME; exit}' "${STATUS_FILES[@]}")"
          if [ -n "$prev_file" ]; then
            echo "중단: 같은 학습 완료 기록이 있습니다: $prev_stage ($prev_file)"
            echo '새 시드를 선택하거나 의도적 재현 시 BAEKGU_NIGHT_ALLOW_REPEAT=1을 지정하세요.'
            exit 1
          fi
        done
      done
    done
  fi
fi

"$LAB/isaaclab.sh" -p -c 'import torch; assert torch.cuda.is_available(), "CUDA unavailable"; print("CUDA_OK:", torch.cuda.get_device_name(0))'

NOW="$(date +%s)"
if [ -n "${BAEKGU_NIGHT_UNTIL:-}" ]; then
  if ! DEADLINE="$(TZ=Asia/Seoul date -d "$BAEKGU_NIGHT_UNTIL" +%s)"; then
    echo '중단: 마감 시각 형식이 잘못됐습니다.' >&2; exit 2
  fi
else
  TODAY="$(TZ=Asia/Seoul date +%F)"
  DEADLINE="$(TZ=Asia/Seoul date -d "$TODAY 09:00:00" +%s)"
  if [ "$NOW" -ge "$DEADLINE" ]; then
    DEADLINE="$(TZ=Asia/Seoul date -d "$TODAY 09:00:00 tomorrow" +%s)"
  fi
fi
CUTOFF=$((DEADLINE - 1800))
[ "$NOW" -lt "$CUTOFF" ] || { echo '중단: 설정한 마감까지 새 작업을 시작할 시간이 부족합니다.'; exit 1; }

mkdir -p "$HOME/BAEKGU/logs"
NIGHT_ROOT="$(mktemp -d "$HOME/BAEKGU/logs/swarm_night_XXXXXXXX")"
echo "NIGHT_ROOT: $NIGHT_ROOT"
echo "프로필: $NIGHT_PROFILE · 학습 시드: ${PROFILE_SEEDS[*]} · 평가 시드: ${EVAL_SEEDS[*]}"
echo "마감: $(TZ=Asia/Seoul date -d "@$DEADLINE" '+%F %T %Z'); 30분 전부터 새 작업을 시작하지 않습니다."
printf '%s\n' "$EXPECTED_COMMIT" > "$NIGHT_ROOT/commit.txt"
printf 'profile=%s\ntrain_seeds=%s\neval_seeds=%s\ndeadline_epoch=%s\n' "$NIGHT_PROFILE" "${PROFILE_SEEDS[*]}" "${EVAL_SEEDS[*]}" "$DEADLINE" > "$NIGHT_ROOT/experiment.txt"
sha256sum "$POLICY/policy.json" "$POLICY/policy.npz" "$USD" > "$NIGHT_ROOT/input_hashes.txt"
if [ "$NIGHT_PROFILE" = full ]; then
  sha256sum "$OLD_MAPPO_0" "$OLD_MAPPO_1" "$OLD_IPPO_0" "$OLD_IPPO_1" >> "$NIGHT_ROOT/input_hashes.txt"
fi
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
      --num_envs 256 --seed "$env_seed" --eval_seeds "${EVAL_SEEDS[@]}" \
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
        --extra_mass 0.15 --accel 0 --delay_min 1 --delay_max 2 --label "$stage" --csv "$csv") > "$log" 2>&1; then
      :
    else
      code=$?
      fail_stage "$stage" "$log" "$code"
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

case "$NIGHT_PROFILE" in
  full)
    for ALG in MAPPO IPPO; do train_and_evaluate "$ALG" 2 all_on; done
    evaluate_existing
    diagnose_falls
    evaluate_single_walk
    for ALG in MAPPO IPPO; do train_and_evaluate "$ALG" 3 all_on; done
    for CONDITION in zero delay; do
      for TRAIN_SEED in 2 3; do
        for ALG in MAPPO IPPO; do train_and_evaluate "$ALG" "$TRAIN_SEED" "$CONDITION"; done
      done
    done
    ;;
  tracking)
    for TRAIN_SEED in "${PROFILE_SEEDS[@]}"; do
      for ALG in MAPPO IPPO; do train_and_evaluate "$ALG" "$TRAIN_SEED" all_on; done
    done
    ;;
  ablation)
    for CONDITION in all_on zero delay; do
      for TRAIN_SEED in "${PROFILE_SEEDS[@]}"; do
        for ALG in MAPPO IPPO; do train_and_evaluate "$ALG" "$TRAIN_SEED" "$CONDITION"; done
      done
    done
    ;;
  diagnostics)
    diagnose_falls
    evaluate_single_walk
    ;;
esac

echo "ALL_NIGHT_RUNS_DONE: $NIGHT_ROOT"
