# D2 대칭 링크 배치와 간섭 범위 — 예비 I

**상태: 간섭 프록시 후보. 실물 조립·출력 발주 승인이 아니다.** 허벅지 +는 발이 뒤로, 무릎 -는 더 굽힘이며 D2 linkage CSV와 같은 부호다. 설계 자세는 +0.35 / -0.52 rad다. 작업 범위는 허벅지 -0.05…+0.70, 무릎 -1.20…-0.30 rad다.

> **후속 후보 L:** 아래 304/74 자세 결과는 K 당시 z=14 mm, 10 mm 크랭크의 보존 기록이다. 최신 축·베어링 후보와 재실행 결과는 [`../prearrival_L/README.md`](../prearrival_L/README.md) 및 `supported_candidate_*` / `supported_stop_boundary_*` 파일을 기준으로 본다.

## 대칭 축 배치

9 mm 허벅지와 10 mm S-C 크랭크를 각각 중심 z=14 mm로 두고, B-C 짧은 링크·rocker·A-P 링크·K-P 크랭크를 z=2…7 mm와 21…26 mm에 한 장씩 배치했다. 두 외측 면의 중앙면은 중앙 부재에서 각각 ±9.5 mm다. B-C 링크는 크랭크와 2 mm 간격을, K-P 크랭크는 허벅지와 2.5 mm 간격을 둔다. 이상적으로 하중이 좌우 50/50이면 두 링크 합력면 편심은 0 mm다.

이 대칭 후보는 중앙 crank/thigh를 이전 K 후보보다 케이스 끝에서 각각 8 mm / 7.5 mm 더 멀리 놓는다. 실제 servo horn·축 길이, shoulder 받침과 연결부는 아직 없다. 대칭 link만으로는 하중 분담이 고정되지 않으므로 핀 지지와 실제 강도 검토는 [`../prearrival_K/README.md`](../prearrival_K/README.md)를 본다.

허벅지 S 보스의 회전 여유 절개는 -0.10…+0.75 rad를 포괄하는 고정 형상이다. 171개 표본에서 horn 보스 대리형상과 최소 2.5 mm 간격을 확인했다. 실제 혼, 축, 나사, 베어링의 상세 형상은 아직 포함하지 않았다.

## C030 혼 결합부와 1.2 mm 채널

사용자가 보고한 Bambu A1 / PLA+ C030 시험에서 중앙 레지스터와 M3 구멍 사이가 갈라졌다. 허용 반경 여유 `g=0.30 mm`에서 웹은 `1.0 - 2g = 0.40 mm`다. 기본 `g=0.20 mm`도 0.60 mm뿐이다. SCAD에서 웹이 1.2 mm 미만이면 중앙 레지스터와 각 M3 구멍을 1.2 mm 폭 관통 채널로 합친다. 이 규칙은 허벅지와 servo crank에 적용했다. 채널은 약한 한 줄 웹을 없애지만 혼 접촉면과 국부 응력을 바꾸므로 실물 재시험이 필요하다.

## 다시 생성한 프록시 스윕

| 검사 | 관절 자세 | 비교 pair | overlap | 2 mm 미만 | 최소 간격 |
|---|---:|---:|---:|---:|---:|
| 작업 범위, 0.05 rad 격자 | 304 | 24,928 | 0 | 0 | 2.000 mm |
| provisional stop 경계 | 74 | 6,068 | 0 | 0 | 2.000 mm |

임시 stop 경계는 작업 범위 바깥 0.02 rad인 허벅지 -0.07 / +0.72, 무릎 -1.22 / -0.28 rad다. 최소 proxy gap은 허벅지 -0.07 / 무릎 -1.22 rad의 carrier–왼쪽 A-P link에서 2.000 mm다.

비교에서 제외한 9쌍은 carrier–servo 두 쌍과 의도된 pin 접합 일곱 쌍이다: 좌우 rocker–B-C, rocker–A-P, A-P–K-P 및 thigh–shin. 해당 접합부는 핀 구멍이나 베어링을 만든 것이 아니며 접촉 형상과 체결 간격을 확인하지 않았다. 계산은 기록된 2D 단면을 축 방향 구간으로 압출한 프록시이고, 실제 servo·horn·shaft, 핀·베어링, shoulder/chassis, 배선, 스토퍼 솔리드, 공차와 변형은 제외한다. 격자 표본은 연속 동작 전체를 증명하지 않는다.

두께·구간·외곽·제외 쌍·재현 스크립트는 [`relief_candidate_input.json`](relief_candidate_input.json)에 기록하고, 전체 pair 행과 출처 해시는 아래 summary/CSV에 남긴다.

- [`relief_candidate_summary.json`](relief_candidate_summary.json) / [`relief_candidate_sweep.csv`](relief_candidate_sweep.csv)
- [`relief_stop_boundary_summary.json`](relief_stop_boundary_summary.json) / [`relief_stop_boundary_sweep.csv`](relief_stop_boundary_sweep.csv)

## 스토퍼와 제어 범위

기계 스토퍼 후보 위치는 작업 범위보다 0.02 rad 바깥이다. 형상, 접촉면, 체결부, 하중 경로는 미설계다. 사용자는 관절 좌표 소프트웨어 제한을 먼저 적용하고 서보 레지스터를 더 넓은 마지막 안전망으로 사용할 계획이다. 이 PR은 실제 정책 클리핑, 컨트롤러, 레지스터 또는 스토퍼를 적용하거나 검증하지 않았다. S 서보의 각도는 `m(q_thigh,q_knee)`로 연동되므로 고정 서보 레지스터 구간 하나가 지정한 직사각 관절 범위를 전부 표현하지 않는다.

## 재현

```bash
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_I/run_relief_sweep.py
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_I/run_relief_sweep.py --stop-boundary
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_I/check_relief_geometry.py
PYTHONPATH=/usr/lib/freecad-python3/lib python3 dev/hardware/d2/prearrival_K/calculate_reinforced_candidate.py
python3 dev/hardware/d2/prearrival_K/check_candidate_outputs.py
```

간섭 결과와 2.94 N·m 강도·질량 스크리닝은 K 기록에서 함께 확인한다. 실제 핀·베어링 치수, shoulder 받침, stop 솔리드와 하네스를 설계한 뒤 최종 전체 조립으로 다시 검사한다.
