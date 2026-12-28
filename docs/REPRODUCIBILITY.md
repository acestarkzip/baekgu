# 재현성 점검표 / Reproducibility checklist

목표: 다른 사람(또는 장비를 바꾼 미래의 우리)이 이 저장소만으로 같은 결과를 다시 만들 수 있게 한다. [VERIFICATION G11](VERIFICATION.md)의 준비 목록이다. 2026-12-21 점검, 2026-12-23 갱신.

## 점검 결과

| # | 항목 | 상태 | 위치 / 다음 조치 |
|---|---|---|---|
| 1 | 개발 장비와 소프트웨어 버전 | 있음 | [MacBook·Ubuntu 노트북 명세](DEVELOPMENT_MACHINES.md) · [AWS 클라우드 명세](CLOUD_ENVIRONMENT.md) (cloud snapshot: g6e.4xlarge, Isaac Sim 4.5.0-rc.36, Isaac Lab commit dca126ac) |
| 2 | 시험 기록 (성공/실패, 수치, 교훈) | 있음 | [experiments/](../experiments/README.md), [CHANGELOG](../CHANGELOG.md) |
| 3 | 현재 시뮬레이션 설정 | **부분** | 상속 코드에 패치 스크립트를 순서대로 적용해야 만들어진다 (아래 "재현 순서"). 걸음이 확정되면 최종 설정을 BAEKGU 전용 코드로 올린다 |
| 4 | 학습된 정책 파일과 학습 로그 | **없음** | `isaac_lab/runs/`는 Git에서 제외. Ubuntu는 **대여 장비**라 반납하면 사라진다. 의미 있는 run은 날짜별로 압축해 Mac과 GitHub Release에 보관 |
| 5 | 영상 | 부분 | 휴대폰 조종 GIF(이전 정책), 서보 가속 비교 GIF(이전 정책 #2) 있음. 확정 정책은 `isaac_lab/play.py --video`로 10초 영상 저장 |
| 6 | 반복 시험 (seed) | **없음** | 모든 학습이 seed 0 한 번. G03 기준은 seed 3개. 최종 후보만 `--seed 1`, `--seed 2` 추가 |
| 7 | 구매 부품 목록 (BOM) | 부분 | [hardware](../hardware/README.md)에 구매 내역. 도착 후 실물 치수/무게/케이블 길이 실측 추가 |
| 8 | 서보 도착 검수 기록 | 부분 | ID, 통신, 전압, 온도, 가운데 맞추기 12개 완료 ([servo-arrival](../experiments/servo-arrival/README.md)). 무게·치수, 통신 끊김 정지는 NOT_RUN |
| 9 | 서보 실측 특성 | 부분 | 무부하 지연·속도·가속은 측정해 서보 모델에 반영(PR 67). 부하 시 토크/속도, 발열, 회전자 관성은 없음. 원시 CSV는 Git에 없음 |
| 10 | CAD 원본과 출력 설정 | 부분 | 혼 시험편은 SCAD·STL·출력 설정 있음 ([print_I](../hardware/d2/print_I/README.md)). 다리 부품은 PR 31 초안 (출력 불가 상태) |
| 11 | 배선도와 전원 구성 | 초안 | [전원 예비안](../hardware/d2/prearrival_G/power_and_mounting_plan.md). 배터리·퓨즈·비상 정지·IMU·제어 컴퓨터는 미선정 |
| 12 | 조립 순서 사진 | 없음 | 다리 1개 조립 때부터 단계별 사진 |

## 현재 시뮬레이션 상태 재현 순서 (2026-12-21 기준)

깨끗한 main에서, 저장소 루트에서 실행한다. 상속 파일을 직접 바꾸므로 커밋하지 않는다. 되돌리기: `git checkout -- isaac_lab simulation`.

```bash
export LAB=~/nvidia_dli/IsaacLab; export OMNI_KIT_ACCEPT_EULA=YES
T=experiments
cp simulation/baekgu.urdf simulation/yertle.urdf   # 백구 흰색 몸통 (색만 다름, 아래 패치가 이 파일을 고침)
bash $T/servo-c018/apply_c018_sim.sh          # C018 토크/속도, 몸통 1.85 kg
python3 $T/gait-c018/apply_knee_back.py       # 1차: 무릎 뒤로, 목표 clip, 키 0.22
"$LAB/isaaclab.sh" -p "$LAB/scripts/tools/convert_urdf.py" simulation/yertle.urdf simulation/usd/yertle.usd --merge-joints --headless
for s in apply_gait_fix2 apply_gait_fix3 apply_gait_fix4 apply_gait_fix5 apply_gait_trot apply_gait_trot2 apply_gait_trot3 apply_gait_trot4 apply_gait_trot5 apply_sim_fix apply_sim_fix2 apply_stance2 apply_stance3 apply_stance4; do
  python3 $T/gait-c018/$s.py
done
cp $T/servo-c018/eval_walk_load.py .
"$LAB/isaaclab.sh" -p isaac_lab/train.py --headless --max_iterations 1500
```

각 단계의 결과와 실패 이유는 [gait-c018](../experiments/gait-c018/README.md)에 있다. 트롯 2단계는 실패했지만 3단계 스크립트가 그 변경을 되돌리므로 순서대로 적용하면 된다. 마지막 `apply_sim_fix`(PhysX 반복 16/2)가 빠지면 무릎이 주저앉으므로 꼭 적용한다. 이 순서는 2026-12-21 "자세 4" 행까지 재현한다. 이전 정책 #2와 현재 정책 #6은 아래 이어서 적용한다. 첫 줄의 `cp`는 백구를 흰색으로 학습·표시하기 위한 것으로, 물리와 형상은 바꾸지 않는다 (`python3 simulation/check_fixed_colors.py`로 확인).

### 정책 #2까지 이어서 (2026-12-23 정리)

위 순서 다음에 적용한다. 2026-12-23에 깨끗한 작업본에서 모든 패치가 순서대로 적용되고 문법 검사를 통과하는 것까지만 확인했다. 학습 재현은 NOT_RUN.

`apply_servo_d2.py`는 스크립트 옆에 `linkage_D2.csv`가 있어야 하는데 이 파일은 Git에 없다. 같은 열을 가진 STEP D의 D2 표를 복사해 쓴다 (당시 노트북에서 쓴 파일과 같은지는 미확인).

```bash
G=experiments/gait-c018
cp $G/linkage/step_d/linkage_sweep_D2.csv $G/linkage_D2.csv     # 커밋하지 않음
for s in apply_servo_d2 apply_deploy_student apply_robust apply_stance_offset; do python3 $G/$s.py; done
"$LAB/isaaclab.sh" -p $G/check_action_offset.py --headless      # OFFSET_OK 확인 후 학습
"$LAB/isaaclab.sh" -p isaac_lab/train.py --headless --max_iterations 1500
"$LAB/isaaclab.sh" -p isaac_lab/distill.py --headless --teacher <선생 run>/model_1499.pt
```

### 현재 정책 #6까지 이어서 (2026-12-23)

위 #2 순서에서 학습 명령 앞에 두 줄을 더한다 ([기록](../experiments/gait-c018/README.md#회전자-관성을-넣은-재학습-6-2026-12-23-저녁--실측-가속-30에서도-걸음)). 학습 재현은 NOT_RUN. 관절 목표 범위를 좁히는 `apply_joint_range.py`는 #6 학습에 적용한 기록이 없다.

```bash
python3 $G/apply_servo_profile.py --accel 0      # 지연 20~40 ms, 가속 제한 끔
python3 $G/apply_armature.py --armature 0.018    # 회전자 관성 (추정값, C018 미측정)
grep -n armature isaac_lab/yertle_cfg.py         # 줄이 있는지 확인: 첫 실행은 이것이 빠져 다시 했다
```

재학습 #3\~#5와 이어 학습은 여기에 `apply_servo_profile.py --accel <값>`을 더한다. #5는 `apply_gait_slow.py`로 `isaac_lab/gait_prior.py`의 기준 걸음도 바꾸므로, #2에서 이어 학습하기 전에 `python3 $G/apply_gait_slow.py --period 0.5 --lift 0.40`으로 되돌린다 (`finetune_curriculum.sh`는 이것을 확인하지 않는다).

## 학습 결과 보관 (Ubuntu에서)

```bash
cd ~/baekgu-repo
R=$(ls -td isaac_lab/runs/yertle_flat/*/ | head -1)
tar czf ~/baekgu_run_$(basename $R).tgz -C $(dirname $R) $(basename $R)
```

압축 파일에는 정책(`model_*.pt`), 학습 설정(`params/env.yaml`, `agent.yaml`), 텐서보드 로그가 들어 있다. 어떤 시험 행과 연결되는지 README에 파일 이름을 적는다.
