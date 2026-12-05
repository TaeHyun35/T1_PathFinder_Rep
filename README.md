# 길잡이 (PathFinder)

Physical AI 1팀 **길잡이(PathFinder)** 프로젝트 저장소

> 사람이 "기린, 강아지, 코끼리 순서로 찾아 줘"라고 말하면, 손 달린 로봇이 스스로 미로를 돌며 동물 카드의 위치를 기억하고,
> 말한 순서대로 카드 앞 판을 로봇 손으로 밀어 키를 누릅니다. 순서가 맞으면 문이 열리고 로봇이 스스로 나갑니다.

- 기간: 2026-11 ~ 2026-12-07 (최종 발표 2026-12-10)
- 계획서: [프로젝트_계획서_1205.pdf](docs/03_design/프로젝트_계획서_1205.pdf) / [전체 계획 v1](docs/06_progress/plan/plan_v1.md)

## 팀원

| 이름 | GitHub ID | 역할 |
|---|---|---|
| 김태현 | [@TaeHyun35](https://github.com/TaeHyun35) | 모든 분야 함께 (설계 · 구현 · 시험 · 발표), 저장소 관리 |
| 유세진 | [@higogo1](https://github.com/higogo1) | 모든 분야 함께 (설계 · 구현 · 시험 · 발표) |
| 오병주 | [@OH-BJ](https://github.com/OH-BJ) | 모든 분야 함께 (설계 · 구현 · 시험 · 발표) |

## 미션 흐름

![미션 흐름](docs/assets/readme/plan_flow.png)

1. **명령**: 찾을 동물 3마리와 순서를 말하면 로봇이 따라 말해 확인합니다.
2. **둘러보기**: 자율주행으로 미로를 돌며, 카메라가 모든 벽면을 한 번씩 볼 수 있는 자리에서 카드의 동물·숫자와 벽 위 위치를 기록합니다.
3. **출발점 복귀**: 길을 찾아 출발 자리로 돌아옵니다.
4. **카드 누르기**: 말한 순서대로 카드 앞에 가서 가운데를 맞추고, 로봇 손으로 카드가 붙은 판을 밀어 뒤의 키를 누릅니다.
5. **문 열기, 탈출**: 노트북이 눌린 순서를 확인해 문(피코 + 모터)에 "열기" 신호를 보내고, 로봇은 라이다로 문이 열린 것을 보고 나갑니다.

## 시스템 구성

![시스템 구성](docs/assets/readme/plan_system.png)

| 구분 | 내용 |
|---|---|
| 로봇 | Raspbot V2 (라즈베리파이 5, 메카넘 바퀴 4개), RPLIDAR A1, C270 카메라 |
| 손 | AiHand (손가락 5 + 손목, micro:bit 블루투스) |
| 노트북 | 음성 듣기(Qwen3-ASR 0.6B) · 말하기(Windows TTS), 카드 인식(YOLO11n), 키 순서 확인, 문 신호, 기록 |
| 미로 쪽 장치 | 카드마다 키 + 판(폭 19 cm), 피코가 키 신호를 노트북에 전달. 문은 피코 + 모터 |
| 누르기 VLA | SmolVLA (비교: ACT), Isaac 디지털 트윈 데이터 + 실제 로봇 카메라 데이터 |

## 핵심 기술

| 기능 | 방법 |
|---|---|
| 위치 찾기 | 바퀴 거리 + 라이다 점을 미로 벽에 맞추기(ICP). 벽 한 면만 보이는 등 믿기 어려운 맞춤은 버림 |
| 길찾기 | A* (5 cm 칸, 8방향). 손끝·몸이 벽에서 띄울 거리와 회전할 때 손이 쓸고 가는 자리까지 검사 |
| 카드 위치 | 카메라로 본 카드를 벽면에 붙여 여러 번 모으고, 가장 많이 나온 벽면으로 정함 |
| 키 누르기 | 카드 앞에서 가운데 맞추고 방향을 유지하며 밀기, 키 신호가 오면 물러남 |
| 실패 대응 | 길이 막히면 벽 여유를 늘려 다시 길찾기, 카드를 못 찾으면 한 번 더 둘러보기 |

미로 통로(60 cm)가 손 포함 회전 지름(약 62 cm)보다 좁아서, **손이 벽에 닿지 않는 것**을 가장 먼저 지키도록 만들었습니다.

## 미로와 시뮬레이션

| 실제 미로 (2.4 x 1.8 m, 4 x 3칸) + 둘러보기 자리 | 시뮬레이션 한 판의 로봇 경로 |
|---|---|
| ![미로](docs/assets/readme/plan_maze.png) | ![시뮬 경로](docs/assets/readme/sim_run.png) |

실제 미로와 로봇 크기, 바퀴 헛돎, 직진할 때 휨, 카메라 위치, 무작위 카드 배치를 넣은 2D 시뮬에서 반복 시험하고 고쳤습니다.

| 시뮬 시험 (처음 보는 무작위 카드 배치) | 성공 | 손 닿음 | 평균 시간 |
|---|---|---|---|
| 100판, 속도 0.16 m/s | 100/100 | 0 | 216초 |

시뮬 결과이며, 실제 미로 결과는 따로 기록합니다. 자세한 고친 과정: [작업 기록 12/03~12/04](src/maze_mission/docs/worklog_1203_1204.md)

## 바로 실행하기

| 하고 싶은 것 | 어디서 |
|---|---|
| 로봇 + 노트북으로 미션 실행 (팀원 노트북용 묶음) | [handoff/maze_robot/README.md](handoff/maze_robot/README.md) |
| AI 도우미(Claude Code, Codex 등)에게 순서대로 맡기기 | [handoff/maze_robot/AGENTS.md](handoff/maze_robot/AGENTS.md) |
| 코드 보기, 시뮬 돌리기 | [src/maze_mission/README.md](src/maze_mission/README.md) |
| 브라우저 3D 시뮬, 11/28 단계별 시연 페이지 | [GitHub Pages](https://taehyun35.github.io/T1_PathFinder_Rep/) (`docs/sim/`, `docs/demo/`) |

로봇 없이 시뮬 한 판 (노트북):

```
cd src/maze_mission
python mission.py run --sim --known --maze real --stage keys --seed 1 --no-record
```

결과 그림은 `src/maze_mission/logs/`에 저장됩니다.

## 폴더 구조

```
T1_PathFinder_Rep/
├── src/maze_mission/       # 지금 쓰는 코드 (로봇 · 노트북 · 피코 · 시뮬)
├── handoff/maze_robot/     # 팀원 노트북에서 바로 실행하는 묶음 (배치 파일 + 모델)
├── docs/
│   ├── 01_idea/            # 아이디어 · 기획
│   ├── 02_research/        # 자료조사
│   ├── 03_design/          # 설계, 계획서 PDF
│   ├── 04_implementation/  # 구현 · 실험 기록
│   ├── 05_management/      # 회의록 · 결정사항 · 역할
│   ├── 06_progress/        # 전체 계획 + 진행 기록 (추가만 가능)
│   ├── sim/, demo/         # 브라우저 3D 시뮬, 11/28 시연 페이지 (GitHub Pages)
│   └── assets/readme/      # 이 README 그림
├── hardware/               # 부품 목록, CAD, 회로
└── archive/                # 지금은 안 쓰는 예전 코드 (기록용)
```

`archive/`에는 초반 실험(VR 원격 조종, 음성 집기), 벽 따라가기 · 테이프 미로 시절 코드와 예전 모델이 있습니다. 지금 미션에는 쓰지 않습니다. 자세한 목록은 [archive/README.md](archive/README.md).

## 06_progress 작성 규칙 (필수)

**`docs/06_progress/`의 기존 파일은 누구도 수정 · 삭제 · 이름 변경할 수 없습니다. 본인이 진행한 내용을 새 파일로 추가만 합니다.**

1. 진행 기록은 `docs/06_progress/log/YYYY-MM-DD_본인GitHubID.md` **새 파일**로 올립니다. 같은 날 두 번째부터는 `_2`, `_3`을 붙입니다.
2. **본인 ID로 된 파일만** 만들 수 있습니다.
3. 전체 계획을 바꿀 때는 `plan/plan_vN.md`를 새로 만듭니다. 가장 큰 번호가 최신 계획입니다.
4. 이전 기록이 틀렸으면 고치지 말고, 다음 기록에 "정정" 항목으로 적습니다.

PR마다 [`progress-guard`](.github/workflows/progress-guard.yml) 검사가 자동으로 확인합니다. 자세한 내용은 [06_progress/README.md](docs/06_progress/README.md).

## 작업 방식

1. `main`에서 브랜치를 따서 작업합니다: `feat/설명`, `fix/설명`, `docs/설명`
2. 커밋 메시지 접두어: `feat:` `fix:` `docs:` `refactor:` `exp:`(실험) `chore:`
3. **PR**을 올리고 리뷰 1명 + 자동 검사 통과 후 merge합니다. `main`에 직접 push하지 않습니다.
4. 데이터셋 · 큰 모델 · 영상은 git에 올리지 않습니다. 실행에 꼭 필요한 작은 모델(카드 인식 5 MB, 손 모양 3 MB)만 예외로 넣었습니다.
