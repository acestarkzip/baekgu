# D2 두 서보 받침 및 축 방향 배치 — 3D 외형 검토 H

**출력 발주 불가.** 이 디렉터리는 배치·계산 방법을 재현할 수 있는 예비 3D 외형 모델이다. 실제 하중을 견디는 캐리어 및 체결 조립도가 아니다. 사용자가 요청한 어깨 받침 → 링크 축 방향 조립 → 허벅지 +0.70 rad 검토 순서로 진행하면서, 미완료 항목과 수치의 적용 범위를 함께 기록한다.

S-C 크랭크와 허벅지의 간격을 개선한 후속 예비 후보는 [`../prearrival_I/README.md`](../prearrival_I/README.md)를 참고한다. 이 H 결과는 변경 전 기록으로 유지한다.

## 입력과 솔리드

- `dual_servo_stack_initial_1mm.json`: 첫 축 방향 배치. 인접 층 사이 간격 1.0 mm.
- `dual_servo_stack_candidate.json`: 검토용 수정 배치. 인접 층 사이 간격을 2.5 mm로 늘림.
- 둘 다 T=(0,0), S=(-20,-20) mm를 유지하고, 각 서보 포켓 중심선 방향을 U/V 평면에서 45°와 225°로 설정한다. 이는 시험용 배치이며 실물 C018 장착 방향을 확인한 값이 아니다.
- 서보 외곽은 45.4×35.5 mm 직사각 단면과 축 방향 24.6 mm, 기준 축에서 가까운 끝까지 10.2 mm를 사용하는 SO-ARM100 기준 외형 대리물이다. 몸체 측정값이나 혼·장착귀·케이블을 포함한 외형이 아니다. 양쪽 몸체는 Z=-24.6…0 mm로 가정한다.
- 받침은 각 포켓을 둘러싼 3 mm 두께의 칼라 두 개와 12 mm 폭 중앙 연결부의 **압출 솔리드 초안**이다. 컴퓨터상 연결된 단일 솔리드인지만 확인했다. 축 방향 고정, 볼트, 체결 탭, 기존 shoulder에 결합하는 구조와 강도는 설계되지 않았다.
- 허벅지, 정강이, S-C·K-P 크랭크, A-P·B-C 링크와 A-T-B 로커는 저장소 D2 수학 모델로 위치를 계산한 두께 5 mm의 캡슐형 대리 솔리드다. 구멍, 베어링, 실제 부품 윤곽과 혼 보스는 생략했다. 로커는 T축에서 허벅지와 독립적으로 회전해야 하며 동축 베어링 설계가 남아 있다.
- Z 간격은 가정이다. 특히 수정 배치는 정강이 대리 솔리드가 Z=33…38 mm까지 벌어져 핀 길이, 굽힘 하중 및 조립성 검증이 반드시 필요하다. 단순히 간격을 키운 결과를 실물 설계의 합격으로 해석하지 않는다.
- 몸체 포켓과 혼 맞춤 여유는 별도 입력이다. 두 시험 결과는 미확정이다. 이 일정 단면 모델은 **몸체 여유 0.00 mm에서만** 계산하도록 제한하며, 혼 여유는 대리 형상 계산에 적용하지 않는다. 최종 CAD는 시험 결과로 두 값을 독립 반영해야 한다.

## 계산과 재현

`run_proxy_sweep.py`는 이 디렉터리의 JSON과 `dev/tests/gait-c018/linkage/step_d/`의 D2 후보 및 모델을 읽는다. 축 방향을 가진 압출체에 대해 OpenCASCADE의 평면 형상 간 거리·교차 면적과 Z 구간을 조합해 3D 거리와 교차 부피를 계산한다. JSON, 스크립트, 링크 모델·후보의 SHA-256과 FreeCAD·NumPy 버전은 각 summary에 저장된다. 형상·배치를 바꾸면 결과를 다시 생성해야 한다.

예시 환경: FreeCAD Python 모듈, NumPy, SciPy가 같은 Python에서 import 가능해야 한다. Ubuntu에서 FreeCAD 모듈이 `/usr/lib/freecad/lib`에 있을 때:

```bash
PYTHONPATH=/usr/lib/freecad/lib python3 dev/hardware/d2/prearrival_H/run_proxy_sweep.py
PYTHONPATH=/usr/lib/freecad/lib python3 dev/hardware/d2/prearrival_H/run_proxy_sweep.py \
  --config dev/hardware/d2/prearrival_H/dual_servo_stack_initial_1mm.json \
  --prefix dual_servo_initial
PYTHONPATH=/usr/lib/freecad/lib python3 dev/hardware/d2/prearrival_H/check_proxy_math.py
python3 dev/hardware/d2/prearrival_H/make_proxy_preview.py
```

기존 104자세 CSV의 한 행은 한 자세의 한 부품 쌍이다. 13개 허벅지(+0.10…+0.70, 간격 0.05 rad)와 8개 무릎(-0.52…-0.85 rad, 끝점 포함)을 검사했다. 이 범위는 과거 기록이고 현재 정책 #2 설계 범위는 아래에 별도로 제시한다. 두 서보와 자신의 칼라는 의도된 접촉 관계라 쌍에서 제외한다. `REVIEW_GAP`은 설정된 2 mm 미만, `OVERLAP`은 양의 교차 부피, `CLEAR_PROXY_ONLY`는 이 대리 형상끼리의 결과만 뜻한다. 특정 샘플 사이의 연속 경로는 검증하지 않았다.

| 대리 배치 | 검사 행 | 교차 부피가 있는 행 | 2 mm 미만 행 | 최소 간격 |
|---|---:|---:|---:|---:|
| 초기 1 mm 층간 배치 | 4,472 | 0 | 520 | 1.0 mm |
| 수정 2.5 mm 층간 배치 | 4,472 | 0 | 0 | 2.5 mm |

초기 배치의 520행은 5개 부품 쌍 × 104자세로, 가정한 Z 간격에서 생겼다. 수정은 가정한 층간 간격을 늘린 것이고, 실제 핀·베어링이나 기존 프레임이 해당 공간에 들어가는지는 검증하지 않았다. 표의 최소 간격은 위에 명시된 두 체결 접촉 쌍을 제외한 **포함된 대리 형상**에서만 계산했다.

`check_proxy_math.py`는 임의의 교차·분리 예제와 5개 D2 자세의 일부 쌍에 대해 별도 3D OCC 압출·교차 결과를 비교한다. 이는 계산식 검증이며 누락 부품을 포함한 완전한 조립 검사나 실물 강도 검증이 아니다. `dual_servo_proxy_preview.scad`는 같은 수정 입력으로 생성한 기준 자세 미리보기이고 출력용 내보내기는 차단한다.

## 정책 #2 범위 확대

사용자가 전달한 실제 보행 정책 #2 시뮬레이션의 관절 1~99% 구간은 허벅지 -0.01…+0.59 rad, 무릎 -1.16…-0.33 rad다. 64개 환경과 여섯 가지 명령의 요약이며 원본 로그와 최솟값·최댓값은 제공되지 않았다. 기존 무릎 -0.85…-0.52 rad 구간은 이 범위에 충분하지 않다.

새 설계 검사 범위는 요청에 따라 **허벅지 -0.05…+0.70 rad, 무릎 -1.20…-0.30 rad**다. 각각 0.05 rad 간격으로 양 끝점을 포함해 16 × 19 = 304자세를 검사한다. 두 축의 모든 조합을 계산하므로, 시뮬레이션에서 실제로 함께 나타났는지 확인되지 않은 조합도 포함된다. 사용자가 이 관절각은 D2 linkage CSV와 같은 정의라고 확인했다. 허벅지 +는 발이 뒤로, 무릎 -는 더 굽힘이며, 실물 각 서보의 설치 방향과 0점은 별도 보정이 필요하다.

```bash
PYTHONPATH=/usr/lib/freecad/lib python3 dev/hardware/d2/prearrival_H/run_proxy_sweep.py \
  --config dev/hardware/d2/prearrival_H/policy2_stack_candidate.json \
  --prefix policy2_candidate
PYTHONPATH=/usr/lib/freecad/lib python3 dev/hardware/d2/prearrival_H/run_proxy_sweep.py \
  --config dev/hardware/d2/prearrival_H/policy2_stack_initial_1mm.json \
  --prefix policy2_initial
python3 dev/hardware/d2/prearrival_H/summarize_policy2.py
```

각 설정과 결과 파일의 이름은 위 prefix로 구분한다. 기존 104자세 결과도 과거 기록으로 보존한다. 정책의 1~99% 구간 밖 동작, 샘플 사이의 연속 경로, 다른 관절과 빠진 실제 부품에 대한 검증은 별도로 필요하다.

| 대리 배치 | 자세 | 비교 행 | 겹침 행 | 2 mm 미만 행 | 최소 대리 간격 |
|---|---:|---:|---:|---:|---:|
| 초기 1 mm 축 방향 간격 | 304 | 13,072 | 0 | 1,540 | 0.975422 mm |
| 수정 2.5 mm 축 방향 간격 | 304 | 13,072 | 0 | 20 | 0.975422 mm |

수정 배치의 20개 미달 행은 모두 **S-C 무릎 서보 크랭크 대리 형상과 허벅지 대리 형상** 사이다. 허벅지 -0.05 rad의 무릎 19개 표본 모두 0.975422 mm이고, 허벅지 0.00 rad / 무릎 -1.20 rad은 1.586153 mm다. 전체 자세와 pair는 `policy2_candidate_under_2mm.csv`와 전체 `policy2_candidate_sweep.csv`에서 확인한다. 두 수치는 저장된 직선 캡슐 대리 형상과 가정된 Z 위치의 **샘플 결과**다.

새 범위에서는 **기존의 최소 2.5 mm 결과를 더 이상 현재 설계 전 범위의 결과로 사용할 수 없다.** 체적 겹침이 0이라는 사실도 2 mm 미만인 배치의 수용 근거가 아니다. S-C 크랭크와 허벅지의 실제 혼·축·베어링을 포함해 구조를 수정하고, 입력 배치와 계산을 다시 기록해야 한다. 기존 Yertle shoulder/몸체 및 기타 생략 품목까지 포함하기 전에는 발주하지 않는다.

## 여전히 빠진 실물 검사

서보 혼과 샤프트, 서보 장착귀·나사·케이블, 핀·베어링·와셔, 로커의 동축 지지, 기존 Yertle shoulder·몸체, 스토퍼, 부품 변형과 실제 발 패드가 포함되지 않았다. 본 CSV에서 겹침이 없더라도 이 부품들이 조립되거나 움직인다는 근거가 아니다. 완성된 받침과 실제 링크 단면·고정 방식을 만든 뒤, 기존 몸체와 모든 회전 범위 및 부품을 포함해 다시 계산해야 한다.
