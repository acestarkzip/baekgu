# 반복 가능한 야간 시뮬레이션 실험

**시뮬레이션 전용 · 실제 새 프로필 Ubuntu/GPU 실행 NOT_RUN.** 오늘의 야간 스크립트와 분리된 후보이다. 실행 중인 작업은 변경하지 않는다.

## 선택할 수 있는 작업

| 프로필 | 하는 일 | 학습 | 현재 범위 |
|---|---|---|---|
| `tracking` | MAPPO·IPPO의 지정 시드에서 일렬 추종 학습, 규칙과 평가 | 있음 | Isaac Lab, 3대, 가상 위치·서보 |
| `ablation` | 기본·합성 영점 오차 제외·지연 고정 조건에서 학습, 같은 기본 조건으로 평가 | 있음 | 기존 일렬 추종 과제. 지연 고정은 2스텝이지 무지연이 아님 |
| `diagnostics` | 서보 조건별 넘어짐 진단과 기존 단일 보행 평가 | 없음 | 단일 보행은 로컬 입력 해시가 맞을 때만 실행, 아니면 `WALK_SKIPPED` |
| `full` | 기존 야간 55단계 계획 | 있음 | 이전 체크포인트 4개 필요, 학습 시드 2·3 고정 |

각 학습은 이전 모델을 이어가는 것이 아니라 새로 시작한다. 정책 평가에서 기존 규칙들도 함께 평가한다. 지형·환경·시드가 달라지면 비교 가능 여부를 별도로 검토한다. **집결·분산·구역별 임무, 그 임무용 강화학습, 실물 센서/로봇 학습은 아직 준비되지 않았다.** 가상 위치 정답에 잡음을 더한 기존 일렬 추종으로 표시한다.

## 준비와 실행

기본 경로는 `~/baekgu-swarm-eval-fc1df2e` (정확한 코드 커밋 `fc1df2e`), `~/nvidia_dli/IsaacLab`, `~/policy_mjlab4`, `~/baekgu-repo/simulation/usd/yertle.usd`이다. 사용자의 다른 실험·작업 트리를 건드리지 않고, GPU/디스크/입력 해시를 확인해 결과를 `~/BAEKGU/logs/swarm_night_*`의 새 폴더에 저장한다. 기본 입력 해시는 오늘 확인한 policy_mjlab4와 USD에 고정돼 있다.

프로필 목록은 장비나 학습을 시작하지 않고 확인한다.

```bash
bash isaac_lab/swarm/night_profiles.sh list
```

**다음 날 시험할 때의 예시이며, 이미 다른 야간 작업이 실행 중이면 실행하지 않는다.** 아래는 확인된 작업 트리의 새 프로필 스크립트를 사용한다고 가정한다.

```bash
BAEKGU_NIGHT_SEEDS='4 5' \
BAEKGU_NIGHT_EVAL_SEEDS='801 802' \
systemd-inhibit --what=sleep:idle --why='BAEKGU simulation' --mode=block \
  bash isaac_lab/swarm/night_profiles.sh tracking
```

- `BAEKGU_NIGHT_SEEDS`: `tracking`/`ablation`에 쓸 서로 다른 학습 시드 1~16개. 기본 `4 5`. `full`은 2·3 고정이며 `diagnostics`는 학습하지 않는다.
- `BAEKGU_NIGHT_EVAL_SEEDS`: 서로 다른 평가 시드 2개. 기본 `701 702`; 과거 사용 여부는 실험기록을 확인한다. 같은 시드가 완전히 같은 물리 궤적이나 통계적 독립을 보장하지 않는다.
- `BAEKGU_NIGHT_UNTIL='YYYY-MM-DD HH:MM'`: 서울 시간 마감. 미지정 시 다음 오전 9시. 마감 30분 전부터 새 단계를 시작하지 않는다.
- `BAEKGU_ALLOW_RUSTDESK_PID`: 실제 실행 파일이 `/usr/share/rustdesk/rustdesk`인 해당 PID만 GPU 검사에서 선택적으로 허용한다. 매번 PID와 실행 파일을 재확인한다. 다른 GPU 계산 작업은 차단한다. 동시 실행 가능성이나 성능을 보장하지 않는다.
- `BAEKGU_NIGHT_WORKTREE`, `BAEKGU_NIGHT_LAB`, `BAEKGU_NIGHT_POLICY`, `BAEKGU_NIGHT_USD`로 경로를 지정할 수 있다. 작업 트리는 위 커밋이어야 한다. 새로운 정책·USD를 쓰려면 `BAEKGU_NIGHT_POLICY_JSON_SHA`, `BAEKGU_NIGHT_POLICY_NPZ_SHA`, `BAEKGU_NIGHT_USD_SHA`에 각각 검토한 SHA-256을 명시한다. 입력을 바꾸면 기존 모델과의 비교가 달라질 수 있다.

`swarm_night_*/status.tsv`에서 동일 학습명과 `DONE`이 있으면 기본적으로 시작하지 않는다. 의도적 재현은 `BAEKGU_NIGHT_ALLOW_REPEAT=1`로 허용한다. **이 검사는 해당 status 파일만 확인하며 오래된 다른 디렉터리·미완료 체크포인트나 입력 해시 차이를 자동 분석하지 않는다.** 중단된 단계를 자동 재개하지 않고, 기존 결과를 지우거나 덮어쓰지 않는다.

## 아침에 확인

```bash
python3 isaac_lab/swarm/summarize_night.py ~/BAEKGU/logs/swarm_night_XXXXXXXX
```

경로는 실제 결과 폴더로 바꾼다. 완료·실패·진행 중인 단계를 보여 주고, 완료된 평가의 결과 구조를 검사한 뒤 성공·넘어짐·가상 충돌을 **평가 파일별**로 표시한다. 규칙 제어기 결과가 정책 평가마다 반복되므로 여러 파일의 규칙 결과를 독립 표본처럼 더하면 안 된다. 단일 보행 CSV가 유효하면 모델별 넘어짐 합과 최대 추정 RMS/정격을 표시한다. 서보 조건 진단의 상세 수치는 해당 `falls_*.log`에 있다.

`ALL_NIGHT_RUNS_DONE`은 단계의 실행·파일 구조 확인 완료이지 성능 합격이 아니다. `NIGHT_TIME_LIMIT_REACHED`, `NIGHT_STOPPED`, `WALK_SKIPPED` 및 미완료 단계는 별도로 확인한다. 마감·개별 40분 제한 때 진행 중인 단계는 SIGINT 뒤 강제 종료될 수 있다. 체크포인트와 원시 로그는 로컬에 두고, 허락 없이 공개하지 않는다.

새 프로필끼리는 파일 잠금으로 겹침을 방지하고 기존 야간 스크립트·학습·평가 프로세스 및 GPU 계산 작업을 시작 전에 점검한다. 모든 외부 프로그램과의 경합을 완전히 없애지는 못한다. 이 스크립트는 **절전 방지나 온도 차단을 스스로 켜지 않는다**. 예시의 `systemd-inhibit`은 프로세스 실행 중 절전 방지를 요청하며, 온도는 로그로만 남긴다.

## 검증 및 다음 후보

- 오프라인: 가짜 Isaac·GPU 명령과 합성 결과를 사용한 프로필 선택, 중복·동시 실행 차단, RustDesk PID 검사, 55단계 흐름 및 집계 검증.
- 실제 새 프로필: Ubuntu ROS/Isaac GPU 실행 NOT_RUN. 오늘 진행 중인 기존 스크립트와 결과가 자동으로 동일하다는 뜻이 아니다.
- 다음에 준비할 과제: 집결·분산의 가상 목표 배정 → 세 로봇 보행·휴대폰 명령 → 구역별 임무. 실행 가능한 훈련 목록에 추가하기 전 별도 환경·시험·기준이 필요하다. [시연 목표 초안 PR #166](https://github.com/acestarkzip/baekgu/pull/166).

**활용:** 매일 목표에 맞는 검증된 가상 실험을 선택하고, 기록된 조건과 실패를 바탕으로 다음 실험을 정한다.
