# BAEKGU simulation imitation learning MVP / 모방학습

**MuJoCo 폐루프 평가에서 네박자 걸음 전문가와 행동 복제(BC) 모델 모두 엄격한 성공 기준을 충족한 회차가 0/12였습니다.** BC 모델은 넘어지지 않았지만 관절 범위를 벗어난 스텝이 1,942개였습니다. 전문가의 같은 지표는 2개였습니다.

[2026-12-29 실행 기록과 한계](https://github.com/acestarkzip/baekgu/pull/154#issuecomment-8169696724)에 따르면 시연 50개로 CUDA 학습을 마쳤습니다. 수치는 사용자 실행 보고 기준이며 원본 로그와 해시는 별도로 확인하지 않았습니다. G07 전체 검증은 미완료이고 실물 적용은 보류합니다. 이 실험은 교사·학생 증류와 별개이며 실물 제어 코드를 바꾸지 않습니다.

## 무엇을 / What

기존 네박자 걸음 `CrawlController` 또는 개인 보관 mjlab 4차 내보낸 정책을 전문가로 선택하고, 같은 MuJoCo `policy_walk.Robot`에 연결한다. 서로 다른 전문가의 데이터는 섞지 않는다. 첫 실험은 crawl을 권장한다 (0.1 m/s 및 0.3 rad/s 공유 입력 범위, 옆걸음 미지원). 4차도 **같은 저속 명령**에서 새로 비교하며 기존 고속 시험과 결과가 같다고 가정하지 않는다.

- 20 ms 제어 주기, 관절 12개. 관측 51개: gyro, gravity, command, joint position/velocity, 직전 목표 관절각, 직전 명령, 실행 시계의 sin/cos 및 시작 시간 특징. 로봇의 실제 base velocity, 서보 가정값과 같은 privileged observation은 입력하지 않는다. 실행 시계는 전문가의 내부 crawl phase와 다르며 명령 반전·정지 history가 부분 관측될 수 있다.
- 행동은 expert가 요청한 **작업 범위 클립 이후, 지연/가속 모델 이전의 12개 목표 관절각(rad)**. 실제 관절 상태와 구별한다.
- 50개 에피소드, 기본 12초(초기 2초 정지 + 10초 명령), 50 Hz, 각 에피소드의 연속 시간·상태·목표·낙상 여부·case/episode ID를 저장한다. 낙상 후 리셋도 기록하며 성공한 샘플만 골라내지 않는다.
- 전체 에피소드 단위 35/7/8 train/val/test 분리, train 전용 정규화, validation loss로 모델 선택, test는 마지막 정밀도 확인에만 사용. 중복 episode/누락/파일 hash/시간 검증.
- PyTorch MLP 51→128→128→12 (ReLU), AdamW, MSE rad²; CUDA 기본, CPU smoke 별도. NumPy 전용 내보내기와 PyTorch parity 확인(최대 1e-4 rad; 최대 1000 sample). checkpoint/데이터셋은 개인 보관 경로에만 생성한다.
- 동일 새 seed·명령·서보 조건으로 전문가와 BC의 실제 폐루프 MuJoCo 비교. 모델과 dataset hash, 명령/seed, Git SHA, dirty 상태, 개별 episode와 실패를 JSON으로 기록. 주어진 가상의 실제 무부하 응답 적합 서보 파라미터 범위는 확정된 실물 물성값이 아니다. v0.3 기본(나머지 다리 대칭 가정).

## 실행 (Ubuntu, 새 작업본)

기존 학습 작업본에는 변경하지 말고 별도의 worktree에서 실행. 이미 설치한 MuJoCo/PyTorch CUDA 환경을 재사용하거나, 프로젝트의 MuJoCo 환경과 PyTorch CUDA 환경을 **별도로** 확인한다. 기존 Isaac 가상환경에 패키지를 억지로 설치하지 않는다.

```bash
python -c 'import mujoco, numpy, torch; print(mujoco.__version__, torch.__version__, torch.cuda.is_available())'
```

CUDA 환경에서 작은 데이터로 실행 경로를 먼저 점검합니다.

```bash
RUN="$HOME/BAEKGU/il_runs/smoke_$(date +%Y%m%d_%H%M%S)"
python mujoco_sim/imitation/bc.py collect --expert crawl --episodes 10 --seconds 4 --out "$RUN/data"
python mujoco_sim/imitation/bc.py train --data "$RUN/data" --device cuda --epochs 2 --out "$RUN/bc"
python mujoco_sim/imitation/bc.py eval --model "$RUN/bc" --episodes-per-case 1 --seconds 4 --out "$RUN/eval"
```

모든 단계가 정상 종료한 뒤 본 실험 (별도 RUN, 덮어쓰기 금지). 수집/평가는 현재 기존 MuJoCo CPU 실행기, **BC 훈련만 GPU**다.

```bash
RUN="$HOME/BAEKGU/il_runs/crawl_$(date +%Y%m%d_%H%M%S)"
python mujoco_sim/imitation/bc.py collect --expert crawl --episodes 50 --seconds 12 --out "$RUN/data"
for SEED in 0 1 2; do
  python mujoco_sim/imitation/bc.py train --data "$RUN/data" --device cuda --seed "$SEED" --epochs 100 --out "$RUN/bc_$SEED" || break
done
# 비용 확인 후 2회/명령 quick evaluation, 이후 20회/명령 held-out:
python mujoco_sim/imitation/bc.py eval --model "$RUN/bc_0" --episodes-per-case 2 --out "$RUN/eval_quick"
python mujoco_sim/imitation/bc.py eval --model "$RUN/bc_0" --episodes-per-case 20 --out "$RUN/eval_full"
```

같은 방식으로 다른 seed의 학습 모델도 평가한다. 4차 전문가 실험은 다른 RUN에 `collect --expert policy4 --policy "$HOME/policy_mjlab4"`를 사용하며 평가 시에도 동일 `--policy`를 지정해야 한다 (파일 해시 확인). 위 명령은 재현 예시이며 당시 GPU 실험과의 설정 일치는 별도로 확인해야 한다. `--device cpu`는 CPU smoke에만 사용. 새 폴더를 생성하는 명령은 existing output을 거부한다.

## CPU 통합 smoke (2026-12-29)

[CI 52419316884](https://github.com/acestarkzip/baekgu/actions/runs/52419316884): crawl 전문가, v0.3 가정, 10개 × 3초 / 1,500 sample 수집(낙상 0), CPU BC 2 epoch, test 목표각 RMSE 0.31462 rad, NumPy parity 2.38e-07 rad. 별도 6개 × 3초 평가에서 전문가 낙상 0, BC 낙상 12회(누적), 두 방법 모두 strict_success 0/6. 2초 초기 정지 포함 매우 짧은 통합 검사로 학습 품질 평가가 아니며 실패도 보존한다. 모델/데이터는 CI 임시 보관 후 폐기하고 공개 업로드하지 않음. **파이프라인 실행 완료, 보행 성능/실물/G07 PASS 는 아님.** 전체 CUDA 학습 및 정식 held-out 평가 필요.

## 평가 기준 / Limits

검증용 명령: 정지, 전·후진 ±0.1 m/s, 제자리 좌·우 회전 ±0.3 rad/s, 혼합 명령. 혼합 명령의 2초 단위 전환은 12초 전체 에피소드에서 모두 진행된다. 고속·횡이동·충돌 회피는 이번 범위 밖이다.

낙상 횟수, 해당 축의 속도 RMSE, 관절 작업/하드 범위 초과 step 수, 최대 servo 추정 RMS/정격(0.98 N·m 가정)을 기록한다. 운동 평가 구간은 첫 2초 제외, 낙상/부하/범위 검사는 시작 단계 포함. Robot이 낙상 직후 리셋하므로 마지막 물리 pose/load가 누락될 수 있으며 낙상 자체는 기록한다. 부하 수치는 실제 전류·온도 측정이 아니다.

추가 연구용 strict_success 기준(새 실험에 한해 제안): 낙상·하드 범위 초과 0, vx/vy RMSE 각각 ≤0.05 m/s, yaw RMSE ≤0.15 rad/s, 움직이는 전 구간에서 각 명령축 방향 성분의 평균 진행 비율 ≥50 %, 최대 servo 추정 RMS ≤정격. 정지 케이스는 진행비 적용 안 함. 이 결과는 G07/실물 합격이 아니다. 평가 seed는 수집 seed와 겹치면 거부한다. Dataset split은 무작위 episode 단위이며 모든 case의 split별 균등 배분은 보장하지 않는다. 폐루프 독립 평가에서는 모든 case를 각각 시험한다.

기존 MuJoCo 모델은 실물 측정 전 추정값이며, BC가 정답 관절 목표를 복제해도 실제 보행이 안정적이라고 할 수 없다. 결과가 나쁘면 데이터와 실패 원인을 먼저 확인한다. RL-only/IL-only/hybrid의 동일 조건 3 seed 비교, RL 미세조정, LeRobot 어댑터 및 실물 적용은 후속 과제이며 미구현. 목표는 G07의 일부 준비이지 보행 최종 재학습이나 실물 1호기 완성을 지연시키는 것이 아니다.

쓸 곳: 저속 전문가 시연→데이터→BC→독립 폐루프 평가의 재현 가능한 연구 파이프라인.
