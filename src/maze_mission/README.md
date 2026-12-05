# 길잡이 미로 탈출 미션 코드

말로 받은 순서대로 동물 카드를 찾아 누르고, 문을 열어 탈출하는 로봇의 전체 코드입니다.
팀원 노트북에서 바로 실행하는 묶음은 [`handoff/maze_robot/`](../../handoff/maze_robot/README.md)에 있고, 그 묶음은 이 폴더의 `make_handoff.py`로 만듭니다.

![시뮬 경로](../../docs/assets/readme/sim_run.png)

## 무엇이 어디서 도나

| 장치 | 파일 | 하는 일 |
|---|---|---|
| 라즈베리파이 (로봇) | `mission.py` | 상태 기계: 둘러보기 → 출발점 복귀 → 카드 누르기 → 문 → 탈출 |
| 라즈베리파이 | `known.py` | 미로 벽 정보로 길찾기(A*, 손·몸 여유, 회전 검사), 둘러보기 자리 계산, 경로 따라가기, 라이다 위치 맞추기 판정 |
| 라즈베리파이 | `lidar.py` `heading.py` `obstacles.py` | 라이다 읽기, 스캔 맞추기(ICP), 최근 점 쌓기 |
| 라즈베리파이 | `drive.py` `hand.py` `ble_hand.py` | 메카넘 바퀴, AiHand (USB / 블루투스) |
| 라즈베리파이 | `vision.py` `cam_check.py` | 카메라 사진, 카메라 확인 |
| 라즈베리파이 | `link.py` | 노트북 스테이션이 연결해 오는 통로 (노트북은 서버를 열지 않음) |
| 라즈베리파이 | `stop.py` | 비상 정지 (바퀴 멈춤) |
| 노트북 | `pc_station.py` | 음성 듣기(Qwen3-ASR, 예비 Whisper) · 말하기, 카드 인식(YOLO), 키 순서 확인, 문 신호, 기록 |
| 노트북 | `door_open.py` | 문 "열기" 신호 (시리얼 / 와이파이) |
| 노트북 | `run_report.py` | 기록 파일로 성능 표 만들기 (단계별 시간, 성공률, Wilson 95% 신뢰구간) |
| 노트북 | `exit_station.py` | 예비 방식(문 앞 카메라에 손가락 숫자) 판정 |
| 피코 | `pico_keys/main.py` | 카드 키가 눌리면 노트북에 알림 |
| 피코 | `pico_door/main.py` | 문 모터 예시 |
| micro:bit | `microbit_ble/` | AiHand 블루투스 펌웨어 |
| 노트북 (개발) | `sim.py` `learn_known.py` `make_handoff.py` | 2D 시뮬, 주행 설정 찾기, 팀원용 묶음 만들기 |

`explore.py` `frontier.py` `finealign.py` `vwalls.py`는 예전 방식(벽 따라가기, 테이프 미로)에서 쓰던 기능으로, `mission.py`가 아직 불러오기 때문에 남겨 두었습니다.

## 데이터 파일

| 파일 | 내용 |
|---|---|
| `maze_real.json` | 실제 미로 벽, 문, 출발 자리 (2.4 x 1.8 m, 4 x 3칸) |
| `known_tour.json` | 카메라가 모든 벽면을 볼 수 있는 둘러보기 자리 (`make_handoff.py`가 다시 계산) |
| `config.example.json` | 현장 설정 예시. `config.json`으로 복사해 바꿀 값만 적음 |
| `models/animal_cards.pt` | 카드 인식 YOLO11n (동물 6종 + 숫자, 실제 사진으로 다듬음) |
| `models/hand_pose.pt` | 손가락 숫자 분류 (예비 방식용) |
| `tts_lines.md` | 로봇이 하는 말 목록 |

## 실행

로봇 없이 시뮬 한 판 (노트북, 필요한 것: numpy, matplotlib):

```
python mission.py run --sim --known --maze real --stage keys --seed 1 --no-record
```

결과 그림과 기록은 `logs/`에 저장됩니다. `--seed`를 바꾸면 카드 배치가 바뀝니다.

실제 로봇 (파이에서, 노트북 스테이션과 같이):

```
python3 mission.py run --station --known --stage keys --log-tag final     # 파이
python pc_station.py --robot <파이 IP> --voice --keys-serial COM4          # 노트북
```

실제 실행은 배치 파일로 묶어 둔 [`handoff/maze_robot/`](../../handoff/maze_robot/README.md)를 쓰는 것이 편합니다.

## 시뮬 결과 (처음 보는 무작위 카드 배치)

| 시험 | 성공 | 손 닿음 | 평균 시간 |
|---|---|---|---|
| 고치기 전, 20판 | 14 | 2판 | 201초 |
| 최종, 100판 (0.16 m/s) | 100 | 0 | 216초 |
| 최종, 100판 (0.20 m/s) | 99 | 0 | 197초 (손~벽 최소 거리가 1.7 → 0.7 cm 로 줄어 0.16 유지) |

시뮬에는 옆으로 갈 때 바퀴 헛돎(효율 55~95 %), 직진할 때 몸 휨, 카메라 위치(몸 중심 23 cm 앞), 무작위 카드 배치를 넣었습니다.
실패 원인과 고친 내용: [docs/worklog_1203_1204.md](docs/worklog_1203_1204.md)

## 안전

- 로봇을 바로 멈추려면 파이에서 `python3 ~/stop.py` (묶음에서는 `STOP_robot.bat`).
- 비밀번호, 와이파이 정보는 저장소에 넣지 않습니다. `config.json`은 각자 만듭니다.
