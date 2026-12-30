#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
script="$PWD/isaac_lab/swarm/risk_schedule.py"
/usr/bin/python3 "$script" check --finish "${FINISH:-2027-04-05}"
unit="$HOME/.config/systemd/user/baekgu-risk.service"
mkdir -p "$(dirname "$unit")"
if systemctl --user is-active --quiet baekgu-risk.service; then
    echo "이미 실행 중입니다"
    exit 0
fi
if [[ -e "$unit" ]] && ! grep -qx '# BAEKGU simulation schedule' "$unit"; then
    echo "기존 서비스 파일 확인 필요: $unit"; exit 1
fi
cat > "$unit" <<EOF
# BAEKGU simulation schedule
[Unit]
Description=BAEKGU simulated swarm fall-risk training
[Service]
Type=simple
Environment=PYTHONDONTWRITEBYTECODE=1
ExecStart=/usr/bin/python3 "$script" run --finish ${FINISH:-2027-04-05}
TimeoutStopSec=25
KillMode=mixed
[Install]
WantedBy=default.target
EOF
systemctl --user daemon-reload
systemctl --user enable --now baekgu-risk.service
systemctl --user status baekgu-risk.service --no-pager
