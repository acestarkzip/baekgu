# 재현성 점검표 / Reproducibility checklist

목표: 다른 사람(또는 장비를 바꾼 미래의 우리)이 이 저장소만으로 같은 결과를 다시 만들 수 있게 한다. [VERIFICATION G11](VERIFICATION.md)의 준비 목록이다. 2026-12-21 점검.

## 점검 결과

| # | 항목 | 상태 | 위치 / 다음 조치 |
|---|---|---|---|
| 1 | 개발 장비와 소프트웨어 버전 | 있음 | [DEVELOPMENT_MACHINES.md](DEVELOPMENT_MACHINES.md) (Isaac Lab v2.3.2, rsl-rl-lib 3.1.2, torch 2.7.0+cu128, 드라이버 580.196.07) |
| 2 | 시험 기록 (성공/실패, 수치, 교훈) | 있음 | [baekgu/tests/](../baekgu/tests/README.md), [CHANGELOG](../CHANGELOG.md) |
| 3 | 현재 시뮬레이션 설정 | **부분** | 상속 코드에 패치 스크립트를 순서대로 적용해야 만들어진다 (아래 "재현 순서"). 걸음이 확정되면 최종 설정을 BAEKGU 전용 코드로 올린다 |
| 4 | 학습된 정책 파일과 학습 로그 | **없음** | `isaac_lab/runs/`는 Git에서 제외. Ubuntu는 **대여 장비**라 반납하면 사라진다. 의미 있는 run은 날짜별로 압축해 Mac과 GitHub Release에 보관 |
| 5 | 영상 | **없음** | 스크린샷만 있음. 확정 정책은 `isaac_lab/play.py --video`로 10초 영상 저장 |
| 6 | 반복 시험 (seed) | **없음** | 모든 학습이 seed 0 한 번. G03 기준은 seed 3개. 최종 후보만 `--seed 1`, `--seed 2` 추가 |
| 7 | 구매 부품 목록 (BOM) | 부분 | [baekgu/hardware](../baekgu/hardware/README.md)에 구매 내역. 도착 후 실물 치수/무게/케이블 길이 실측 추가 |
| 8 | 서보 도착 검수 기록 | 없음 | 도착 후 12개 각각: ID, 통신, 전압, 온도, 초기 위치, 이상 여부 한 줄씩 ([sts_bus](../baekgu/hardware/sts_bus/README.md) check 출력) |
| 9 | 서보 실측 특성 | 없음 | 단계 응답, 지연, 부하 시 토크/속도. 시뮬레이션 서보 모델을 이 값으로 교체 |
| 10 | CAD 원본과 출력 설정 | 없음 | 재설계 파트의 원본(FreeCAD/STEP), STL, 소재·채움·방향·노즐·출력 시간·무게 |
| 11 | 배선도와 전원 구성 | 없음 | 보드 2개, 서보 버스 순서, 어댑터/배터리, 퓨즈, 비상 정지 |
| 12 | 조립 순서 사진 | 없음 | 다리 1개 조립 때부터 단계별 사진 |

## 현재 시뮬레이션 상태 재현 순서 (2026-12-21 기준)

깨끗한 main에서, 저장소 루트에서 실행한다. 상속 파일을 직접 바꾸므로 커밋하지 않는다. 되돌리기: `git checkout -- isaac_lab simulation`.

```bash
export LAB=~/nvidia_dli/IsaacLab; export OMNI_KIT_ACCEPT_EULA=YES
T=baekgu/tests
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

각 단계의 결과와 실패 이유는 [gait-c018](../baekgu/tests/gait-c018/README.md)에 있다. 트롯 2단계는 실패했지만 3단계 스크립트가 그 변경을 되돌리므로 순서대로 적용하면 된다. 마지막 `apply_sim_fix`(PhysX 반복 16/2)가 빠지면 무릎이 주저앉으므로 꼭 적용한다. 이 순서는 2026-12-21 "자세 4" 행(현재 최고)까지 재현한다. 첫 줄의 `cp`는 백구를 흰색으로 학습·표시하기 위한 것으로, 물리와 형상은 바꾸지 않는다 (`python3 baekgu/simulation/check_fixed_colors.py`로 확인).

## 학습 결과 보관 (Ubuntu에서)

```bash
cd ~/baekgu-repo
R=$(ls -td isaac_lab/runs/yertle_flat/*/ | head -1)
tar czf ~/baekgu_run_$(basename $R).tgz -C $(dirname $R) $(basename $R)
```

압축 파일에는 정책(`model_*.pt`), 학습 설정(`params/env.yaml`, `agent.yaml`), 텐서보드 로그가 들어 있다. 어떤 시험 행과 연결되는지 README에 파일 이름을 적는다.
