# 백구 1호기 설계와 3D 출력

Yertle의 다리 길이와 외장 모양을 유지하고, 서보 자리를 STS3215-C018에 맞춘 설계다. [Isaac Lab 저속 전진](../../experiments/unit1-isaac-0101/README.md)은 시뮬레이션 결과다. **이 설계의 실물 맞춤·조립·부하·발열은 미검증이며 전체 출력이나 주문은 승인되지 않았다.**

- [백구 1호기 조립 모델(STEP)](baekgu_yertle_c018.step)
- [백구 1호기 출력 부품(STL)](stl/) · 출력 방향으로 배치, 단위 mm
- [부품별 출력 설정(CSV)](prints.csv) · 수량, 재질, 벽, 채움
- 이전 설계와의 차이: [설계 비교](../../docs/DESIGN_COMPARISON.md)
- 로봇용 설정: [unit1.py](../../robot/deploy/unit1.py) · [시험](../../experiments/unit1-runtime-0101/README.md)
- 시뮬레이션: [URDF](../../simulation/yertle_c018/README.md) · [무게 시험](../../experiments/yertle-c018-weight/README.md)

## 요점

- 무게 약 2.54 kg (전선 제외, 계산). 처음 목표 2 kg보다 무겁다.
- 서보 자리 여유는 한쪽 0.30 mm다. [이전 D2 시험편](../d2/print_I/README.md)이 꽉 끼었던 기록과 공개된 STS3215 STEP을 근거로 정했고, 이 여유로는 아직 끼워 보지 않았다.
- 볼트 M3·M4, 베어링 6805ZZ·624ZZ 같은 국내에서 살 수 있는 규격으로 맞췄다.
- 1호기 앞 덮개는 눈·귀 구멍이 막힌 `nose_closed_unit1.stl`을 쓴다. `nose.stl`은 카메라와 마이크를 달 때 쓴다.

## 먼저 할 일

[leg_mount_front_left.stl](stl/leg_mount_front_left.stl), [rocker_left.stl](stl/rocker_left.stl), [crank_left.stl](stl/crank_left.stl), [link_left.stl](stl/link_left.stl)를 1개씩만 뽑아 서보, 혼, 베어링을 손으로 끼워 본다. 맞기 전에는 나머지를 출력하지 않는다.

## 남은 문제

- 로커와 크랭크 사이 0.38 mm, 허벅지와 긴 링크 사이 0.44 mm, 허벅지와 로커 사이 0.54 mm로 좁다 (CAD, 왼쪽 앞뒤 다리 304자세에서 충돌은 없음). 출력 오차로 닿을 수 있으니 다리 하나를 조립해 손으로 돌려 본다.
- 허벅지(옆으로 미는 힘)와 뒤 덮개(부딪힘)의 계산 강도가 기준을 겨우 넘는다. 정강이 바깥쪽은 계산 결과가 불확실해 합격으로 치지 않는다.
- 무릎 뒤, 링크, 어깨에 손가락이 끼일 수 있는 틈이 남아 있다.
- 배터리와 배선은 여기에 싣지 않았다. 전원을 넣기 전에 LiPo와 배선을 아는 사람의 확인이 필요하다.
- D2 다리([d2](../d2/README.md))와 부품을 섞어 쓰지 않는다.

원본 Yertle: Copyright (c) 2022 Jerome Alexander Graves, MIT License. 바꾼 이유는 C018 서보의 크기와 국내 부품 규격이다 ([NOTICE](../../NOTICE.md)).
