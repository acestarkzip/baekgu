# BAEKGU — AI 및 개발자 공통 지침 / Shared contributor guidance

## 1차 목표 / Current priority

1월 25일까지 사족보행·군집제어 분야 취업 포트폴리오의 **C++ ROS 2 분산 군집제어**를 최우선으로 개발한다. 1월 31일까지는 예비 기간이다. 로봇별 노드, 단순 모델의 3대·10대 교차로 및 좁은 길 평가, 통신 지연·유실·안전 정지, Isaac Sim 보행 3대 연결과 시연을 단계적으로 검증한다. 일정이 밀리면 10대 시험과 영상 길이를 먼저 줄이고 C++ 코드·단위 시험·통신 끊김 정지는 유지한다.

Through January 25, prioritize a C++ ROS 2 distributed swarm-control portfolio; January 26–31 is contingency. Keep the simulation, physical simulation, and hardware evidence separate.

## 대여 GPU 사용 기간의 연구 우선순위

2027년 4월 초 장비 반납 전까지 GPU 실험을 고를 때 먼저 묻는다.

**지금 이 GPU가 있을 때 확보해야 하는 결과인가?**

- 반납 후 재현하기 어려운 Isaac Lab 대규모 병렬 물리 시뮬레이션을 먼저 배정한다. 후보가 여럿이면 실물 설계·제어 결정에 쓰이거나 포트폴리오에서 방법 선택을 수치로 설명할 수 있는 실험을 우선한다.
- 기존 결과와 진행 중인 작업을 확인해 중복 실행을 피한다. 재실험할 때는 바꾼 조건이나 재현 목적을 적는다. 맥북에서 가능한 분석과 문서화는 병행한다.
- 1월 25일까지 C++ ROS 2 군집제어 개발을 우선한다. GPU 배정 원칙은 아래 재학습 보류와 안전·검증 기준을 그대로 따른다. [반납 전 보존 계획](docs/QUAD-SWARM.md)과 [실험 운영 기록](isaac_lab/swarm/RISK.md)을 참고한다.

## 기본 설계 / Default design

- **기본 설계는 백구 1호기다 (Ace, 2027-01-01).** 설계를 따로 지정하지 않은 요청, 출력, 조립, 새 시험, 로봇용 코드는 [hardware/yertle_c018](hardware/yertle_c018/README.md), [URDF](simulation/yertle_c018/README.md), [robot/deploy/unit1.py](robot/deploy/unit1.py)를 쓴다.
- 구버전 D2와 Yertle 원본은 이전 결과를 재현하거나 비교할 때만 쓰고, 그때는 어느 설계인지 적는다. 부품, 영점 파일, 관절 각도를 섞지 않는다. 차이는 [설계 비교](docs/DESIGN_COMPARISON.md)에 있다.
- `crawl_gait.py`, `servo_map.py`, `baekgu.urdf`와 기존 학습 정책의 수치는 D2 또는 기존 모델 기준이다. 이전 결과를 지키기 위해 그대로 두며, 1호기의 기준으로 쓰지 않는다.

## 개발 원칙 / Development rules

- 최신 사용자 요청과 현재 목표를 우선한다. 1월 25일까지 C++ 군집제어를 우선한다. 기존 안전·검증 기준은 낮추지 않는다.
- 작업 전 현재 branch, commit, local changes 및 관련 PR/검증 기록을 확인한다. 다른 세션의 작업이나 학습 결과를 덮어쓰지 않는다. 필요하면 별도 worktree/branch를 사용한다.
- Yertle에서 완성된 코드·설계·보행 제어 및 기존 백구 결과를 먼저 살펴보고 재사용한다. Ace의 Yertle fork 저장소(acestarkzip/yertle)는 수정하지 않는다. 이 BAEKGU 저장소 안의 상속 파일(CAD/STL/URDF/펌웨어/학습 코드)은 백구에 맞게 개선·업그레이드해도 되며, 바꾼 이유를 기록하고 원 저작자 표기와 MIT 라이선스는 유지한다. 폴더마다 두는 것은 [README의 폴더 표](README.md#폴더-안내)를 따른다: 실물용 코드 `robot/`, 부품·기구 설계 `hardware/`, 시험 기록 `experiments/`, MuJoCo `mujoco_sim/`, 원본 Yertle 자료 `yertle/`.
- MAPPO/IPPO 추가 학습과 새 비교 실험, 보행 정책 재학습, 새 다리·몸통 설계와 실물 걷기는 보류한다. 이미 실행 중인 작업은 중단하지 않고 종료 후 결과만 기록한다. 기존 결과는 비교 기준으로 보존한다.
- 미검증 실물 동작·전원 시험은 사용자 승인 및 기존 안전 기준 없이 실행하지 않는다. 시뮬레이션, 추정값, 정적 검사, 실제 하드웨어 시험을 구분하고 PASS를 추정하거나 과장하지 않는다.
- 실물 서보는 부하·발열·통신 끊김 정지 시험만 남기고, 사용자의 승인 후 기존 안전 기준에 따라 실행한다. 기존 ROS 2·SLAM·Nav2 및 학습 결과는 필요한 곳에 재사용하되 C++ 군집제어 일정을 우선한다.
- 공개 저장소에는 공개 가능한 코드와 결과만 기록한다. 비공개 연구 아이디어, 특허 후보, 투자·사업 정보, 인증정보, 개인 데이터 및 미승인 로그/모델을 게시하지 않는다.
- 관련 범위에 필요한 최소한의 검증을 수행하고 결과를 남긴다. 실물 안전·회귀 검증은 생략하지 않는다. 실제로 하지 않은 코드 실행, 시험, 병합, 배포를 완료라고 표기하지 않는다.

## 문서 언어 / Language of documents

- main에 병합하는 PR은 `CHANGELOG.ko.md`의 그날 요약에 한 줄을 더하고, `CHANGELOG.md`에도 같은 내용을 영어로 적는다. 문서만 바꾼 PR도 적는다.
- 사람이 읽는 페이지는 한글을 먼저 보여 준다 (Ace, 2026-12-29). `README.md` 같은 기본 이름에는 한글만 쓰고, 영어는 같은 폴더의 `*.en.md`에 따로 둔다. 두 페이지 맨 위에서 서로 연결한다. 한 페이지에 두 언어를 번갈아 적지 않는다.
- 새 문서는 한글로 쓴다. 영어 페이지는 필요할 때 만든다. 짝이 되는 영어 페이지가 있으면 수치를 바꿀 때 함께 고친다.

## GitHub 기록 원칙 / Experiment and change record

의미 있는 개발·실험 및 문제 해결 기록에 다음 다섯 항목을 간결하게 남긴다.

1. 무엇을 개발했는가? (What was developed?)
2. 어떤 문제가 발생했는가? (What problem occurred?)
3. 문제의 원인은 무엇인가? (What was the cause? Distinguish hypothesis from confirmed cause.)
4. 어떻게 개선했는가? (How was it changed?)
5. 개선 전후 결과는 어떠한가? (What were the before/after results?)

관련 없는 항목은 N/A, 알 수 없는 원인·측정값은 미확인 또는 NOT_CAPTURED로 표시한다. 비교는 가능한 한 동일 조건의 수치·단위·시험 방법·실험/커밋 ID와 근거를 사용한다. 성공·실패를 모두 기록하되 같은 정보를 여러 문서에 반복하지 않는다. 기존 실험 기록 또는 PR에 핵심 정보를 남기고 필요할 때 인덱스와 연결한다. 대형 checkpoint/원시 로그는 승인 없이 공개하지 않는다.

### 외부에 보여 주는 글 / Public write-ups

README, 개발일지, 아카이브 글처럼 밖에 보여 주는 글에 적용한다.

- 글마다 핵심 수치 1~3개를 시험 조건과 함께 맨 앞에 적는다. 수치가 없으면 없다고 적는다.
- 실측, 시뮬레이션, 계산값을 구분한다. 실물로 확인하지 않은 것을 PoC(실증) 완료라고 쓰지 않는다.
- 마지막에 이 결과를 어디에 쓸 수 있는지 한 줄로 적는다.
- 가격, 협력 상대, 사업 계획은 공개 글에 쓰지 않고 따로 정리한다.

## 참고 문서 / Read as relevant

- [README](README.md): 프로젝트 상태와 근거 링크
- [설계 비교](docs/DESIGN_COMPARISON.md): Yertle 원본, 구버전 D2, 백구 1호기
- [실험 기록](docs/EXPERIMENTS.md): 실험 증거 및 기록 방법
- [검증대장](docs/VERIFICATION.md): 안전 및 정량 검증 기준
- [개발 환경과 작업 흐름](docs/WORKFLOW.md): 장비 역할, 코드 보호 및 Git 규율
- [장기 로드맵](docs/QUAD-SWARM.md): 후속 과제이며 현재 1차 우선순위를 대체하지 않음

Keep this file the single shared source of instructions; `CLAUDE.md` and `GEMINI.md` refer here rather than copying separate rules. In tools that do not load repository instructions automatically, explicitly read this file before work.
