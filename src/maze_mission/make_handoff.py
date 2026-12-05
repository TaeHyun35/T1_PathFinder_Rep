"""12/03 밤: 팀원 노트북에 넘길 폴더 만들기 (코드를 고칠 때마다 다시 실행).

  python maze_mission\\make_handoff.py            -> aihand\\handoff\\maze_robot_<날짜>\\ + 같은 이름 .zip
필요한 것만 모음: 파이 코드, 노트북 스테이션 코드, 모델(카드 YOLO, 손가락 숫자, Whisper small), 피코 코드,
실행 배치 파일(settings.bat 만 고치면 됨), README.md (handoff_src/README.md 에서).
비밀번호/와이파이 정보는 넣지 않음.
"""
import json
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# 12/05: 파이에 실제로 쓰는 파일만 (mission.py 가 불러오는 것 + 비상 정지 + 카메라 확인)
PI_FILES = ["mission.py", "ble_hand.py", "cam_check.py", "common.py", "door_open.py", "drive.py", "explore.py",
            "finealign.py", "frontier.py", "hand.py", "heading.py", "known.py", "lidar.py", "link.py",
            "obstacles.py", "sim.py", "stop.py", "vision.py", "vwalls.py"]
LITE = "--lite" in sys.argv   # 깃허브용: 큰 음성 모델(Qwen, Whisper)은 빼고 0_setup 에서 내려받게
PI_JSON = ["maze_real.json", "known_params.json", "known_tour.json", "config.example.json"]
PC_FILES = ["pc_station.py", "exit_station.py", "door_open.py", "run_report.py"]
MODELS = {
    "animal_cards.pt": "D:/aihand-ml/runs/animal_real/weights/best.pt",
    "hand_pose.pt": os.path.join(ROOT, "tools", "out", "hand_pose", "run", "weights", "best.pt"),
    "whisper/small.pt": os.path.join(os.path.expanduser("~"), ".cache", "whisper", "small.pt"),
}

ROOTCD = "cd /d %~dp0.."     # 하위 폴더의 배치 파일 -> 맨 위 폴더로
RUN = 'ssh -t %PI_USER%@%PI% "cd ~/maze_home && python3 mission.py run --station --known --stage {st} --log-tag {tag}"'

BATS = {
    # ---------- 맨 위: 준비 / 공통 ----------
    "settings.bat": r"""rem ===== 여기만 고치세요 =====
set PI=192.168.137.4
set PI_USER=raspberry
rem 1안 피코 포트 (장치 관리자 - 포트(COM)). 피코가 와이파이면 --keys-url http://피코IP/keys
set KEYS=--keys-serial COM4
rem 문 (피코+모터, 정해지면). 예: --door-serial COM5 --door-cmd OPEN   또는 --door-url http://피코IP/open   비우면 화면에만 표시
set DOOR=
rem 2안 출구 카메라 번호 (노트북 웹캠 0, USB 카메라 보통 1)
set CAM=0
rem 시나리오 전체(full_run)에서 쓸 방식: keys = 1안, gesture = 2안  (테스트로 정한 뒤 고치기)
set PLAN=keys
""",
    "0_setup.bat": r"""cd /d %~dp0
py -3.11 -m venv .venv || python -m venv .venv
.venv\Scripts\python -m pip install --upgrade pip
.venv\Scripts\python -m pip install -r pc\requirements.txt
rem 음성 모델: 폴더에 없으면 인터넷에서 받기 (깃허브에서 받은 경우, 약 2.3 GB)
if not exist pc\models\qwen3-asr-0.6b\config.json .venv\Scripts\python -c "from huggingface_hub import snapshot_download; snapshot_download('Qwen/Qwen3-ASR-0.6B', local_dir=r'pc\models\qwen3-asr-0.6b')"
if not exist pc\models\whisper\small.pt .venv\Scripts\python -c "import whisper; whisper.load_model('small', download_root=r'pc\models\whisper')"
echo.
echo 설치 끝. 다음: 9_sim_test.bat (로봇 없이 확인)
pause
""",
    "1_send_code_to_pi.bat": r"""cd /d %~dp0
call settings.bat
echo 파이(%PI%)에 코드 올리기 - 파이 비밀번호를 입력하세요
scp pi\*.py pi\*.json %PI_USER%@%PI%:maze_home/
echo 끝 (오류가 없으면 성공)
pause
""",
    "2_robot_camera_check.bat": r"""cd /d %~dp0
call settings.bat
echo 로봇 카메라 확인 (1안 녹화 = 로봇 카메라로 카드 밀기 장면 저장)
ssh %PI_USER%@%PI% "cd ~/maze_home && python3 cam_check.py"
if not exist from_pi mkdir from_pi
scp %PI_USER%@%PI%:maze_home/logs/cam_check.jpg from_pi\cam_check.jpg && start "" from_pi\cam_check.jpg
pause
""",
    "STOP_robot.bat": r"""cd /d %~dp0
call settings.bat
ssh %PI_USER%@%PI% "python3 ~/stop.py; pkill -f 'mission[.]py'"
pause
""",
    "9_sim_test.bat": r"""cd /d %~dp0
rem 로봇 없이: 우리 미로 시뮬에서 1안 한 판 (그림은 pi\logs 에)
.venv\Scripts\python pi\mission.py run --sim --known --maze real --stage keys --seed 1 --no-record
pause
""",
    # ---------- test_decide: 1안/2안 정하기 ----------
    "test_decide/T1_keyboard_part_test.bat": ROOTCD + r"""
call settings.bat
rem 1안 부품 테스트: 판을 눌러 키가 한 번씩 찍히는지 (로봇 꺼도 됨). q = 끝
.venv\Scripts\python pc\pc_station.py --robot %PI% --order 기린,강아지,코끼리 %KEYS%
pause
""",
    "test_decide/T2_finger_part_test.bat": ROOTCD + r"""
call settings.bat
rem 2안 부품 테스트: 출구 카메라가 손가락 숫자를 읽는지 (로봇 없이). q = 끝
.venv\Scripts\python pc\exit_station.py --src %CAM% --test
pause
""",
    "test_decide/T3_plan1_robot.bat": ROOTCD + r"""
call settings.bat
echo [테스트] 1안 로봇 시작 (멈추기: Ctrl+C 또는 STOP_robot.bat)
""" + RUN.format(st="keys", tag="test") + r"""
pause
""",
    "test_decide/T3_plan1_pc.bat": ROOTCD + r"""
call settings.bat
rem 마이크로 순서 말하기. 마이크가 안 되면: T3_plan1_pc.bat 기린,강아지,코끼리
if "%1"=="" (.venv\Scripts\python pc\pc_station.py --robot %PI% --voice %KEYS% %DOOR%) else (.venv\Scripts\python pc\pc_station.py --robot %PI% --order %1 %KEYS% %DOOR%)
pause
""",
    "test_decide/T4_plan2_robot.bat": ROOTCD + r"""
call settings.bat
echo [테스트] 2안 로봇 시작 (멈추기: Ctrl+C 또는 STOP_robot.bat)
""" + RUN.format(st="gesture", tag="test") + r"""
pause
""",
    "test_decide/T4_plan2_pc.bat": ROOTCD + r"""
call settings.bat
if "%1"=="" (.venv\Scripts\python pc\pc_station.py --robot %PI% --voice) else (.venv\Scripts\python pc\pc_station.py --robot %PI% --order %1)
pause
""",
    "test_decide/T4_plan2_exitcam.bat": ROOTCD + r"""
call settings.bat
.venv\Scripts\python pc\exit_station.py --robot %PI% --src %CAM% --save data\exit_cam %DOOR%
pause
""",
    "test_decide/T9_get_logs_and_report.bat": ROOTCD + r"""
call settings.bat
if not exist from_pi mkdir from_pi
echo 파이 기록 가져오기 - 파이 비밀번호를 입력하세요
scp -r %PI_USER%@%PI%:maze_home/logs %PI_USER%@%PI%:maze_home/vla_data from_pi\
.venv\Scripts\python pc\run_report.py "from_pi\logs\station_test_2*.jsonl" --name 정하기테스트 --out test_decide\reports
echo 표: test_decide\reports  (decision_sheet.csv 와 같이 보기)
pause
""",
    # ---------- full_run: 정한 방식으로 시나리오 전체 ----------
    "full_run/F1_robot.bat": ROOTCD + r"""
call settings.bat
echo [시나리오 전체] 방식 %PLAN% (keys=1안, gesture=2안). 멈추기: Ctrl+C 또는 STOP_robot.bat
if "%PLAN%"=="keys" echo 1안: 카드 밀기 장면을 로봇 카메라로 자동 녹화 (파이 ~/maze_home/vla_data)
""" + RUN.format(st="%PLAN%", tag="final") + r"""
pause
""",
    "full_run/F2_pc.bat": ROOTCD + r"""
call settings.bat
rem 마이크로 순서 말하기. 마이크가 안 되면: F2_pc.bat 기린,강아지,코끼리
set EXTRA=
if "%PLAN%"=="keys" set EXTRA=%KEYS% %DOOR%
if "%1"=="" (.venv\Scripts\python pc\pc_station.py --robot %PI% --voice %EXTRA%) else (.venv\Scripts\python pc\pc_station.py --robot %PI% --order %1 %EXTRA%)
pause
""",
    "full_run/F3_exitcam_plan2_only.bat": ROOTCD + r"""
call settings.bat
rem 2안(gesture)일 때만 켬
.venv\Scripts\python pc\exit_station.py --robot %PI% --src %CAM% --save data\exit_cam %DOOR%
pause
""",
    "full_run/F9_get_logs_and_report.bat": ROOTCD + r"""
call settings.bat
if not exist from_pi mkdir from_pi
echo 파이 기록 가져오기 - 파이 비밀번호를 입력하세요
scp -r %PI_USER%@%PI%:maze_home/logs %PI_USER%@%PI%:maze_home/vla_data from_pi\
.venv\Scripts\python pc\run_report.py "from_pi\logs\station_final_2*.jsonl" --name 시나리오전체 --out full_run\reports
echo 표: full_run\reports   녹화(1안): from_pi\vla_data
pause
""",
}

REQ = """ultralytics==8.4.204
qwen-asr==0.0.6
openai-whisper==20250625
sounddevice==0.5.6
pyserial==3.5
numpy
opencv-python
pillow
matplotlib
"""


def main():
    stamp = time.strftime("%m%d")
    out = os.path.join(ROOT, "handoff", "maze_robot_lite" if LITE else f"maze_robot_{stamp}")
    if os.path.exists(out):
        shutil.rmtree(out)
    os.makedirs(os.path.join(out, "pi"))
    os.makedirs(os.path.join(out, "pc", "models", "whisper"))
    os.makedirs(os.path.join(out, "pico"))
    os.makedirs(os.path.join(out, "test_decide"))
    os.makedirs(os.path.join(out, "full_run"))
    # 둘러보기 자리: 지금 주행 설정(known_params.json)으로 다시 계산해서 같이 넣음 (파이에서 계산 안 하게)
    sys.path.insert(0, HERE)
    import known
    kp_, mz = known.load_params(), known.load_maze()
    key = json.dumps([mz["walls"], mz["start"], kp_["m_hand"], kp_["m_body"], kp_["cam_min"], kp_["cam_max"], kp_["inc_max"]])
    tour = known.make_tour(mz, kp_)
    json.dump({"key": key, "tour": tour}, open(os.path.join(HERE, "known_tour.json"), "w", encoding="utf-8"))
    print(f"둘러보기 자리 {len(tour['poses'])}개 (못 보는 벽면 점 {tour['uncovered']}/{tour['faces']})")
    # 파이 코드
    for f in PI_FILES:
        shutil.copy(os.path.join(HERE, f), os.path.join(out, "pi", f))
    for f in PI_JSON:
        if os.path.exists(os.path.join(HERE, f)):
            shutil.copy(os.path.join(HERE, f), os.path.join(out, "pi", f))
        else:
            print("주의: 없음", f)
    # 노트북
    for f in PC_FILES:
        shutil.copy(os.path.join(HERE, f), os.path.join(out, "pc", f))
    open(os.path.join(out, "pc", "requirements.txt"), "w", encoding="utf-8").write(REQ)
    for name, src in MODELS.items():
        if LITE and name.startswith("whisper"):
            continue
        if os.path.exists(src):
            shutil.copy(src, os.path.join(out, "pc", "models", name))
        else:
            print("주의: 모델 없음", name, src)
    # 음성 인식 Qwen3-ASR 0.6B (12/04 기본). 허깅페이스 캐시의 링크를 따라가 실제 파일로 복사
    import glob
    snap = glob.glob("D:/aihand-ml/hf-cache/hub/models--Qwen--Qwen3-ASR-0.6B/snapshots/*")
    if LITE:
        pass
    elif snap:
        shutil.copytree(snap[0], os.path.join(out, "pc", "models", "qwen3-asr-0.6b"), symlinks=False)
    else:
        print("주의: Qwen3-ASR 모델 없음")
    shutil.copy(os.path.join(HERE, "pico_keys", "main.py"), os.path.join(out, "pico", "main.py"))
    shutil.copy(os.path.join(HERE, "pico_door", "main.py"), os.path.join(out, "pico", "door_example_main.py"))
    # 12/04: 1안/2안 정하기 테스트 + 기록표
    shutil.copy(os.path.join(HERE, "handoff_src", "DECISION_TEST.md"), os.path.join(out, "test_decide", "DECISION_TEST.md"))
    rows = ["판,방식,말한 순서,성공(O/X),시간(초),손 닿음,몸 닿음,사람 개입,마지막 단계 성공(O/X),실패 원인"]
    for i, (st, od) in enumerate([("1안", "A"), ("2안", "A"), ("1안", "B"), ("2안", "B"), ("1안", "C"), ("2안", "C")], 1):
        rows.append(f"{i},{st},{od},,,,,,,")
    rows += ["", "부품 테스트,방식,번호,성공(O/X),걸린 초,메모"]
    rows += [f"키 판,1안,{k},,," for k in range(1, 11)] + [f"손가락 숫자,2안,{k},,," for k in range(1, 11)]
    open(os.path.join(out, "test_decide", "decision_sheet.csv"), "w", encoding="utf-8-sig").write("\r\n".join(rows) + "\r\n")
    # 배치 파일 (맨 위 / test_decide / full_run)
    for name, body in BATS.items():
        path = os.path.join(out, *name.split("/"))
        os.makedirs(os.path.dirname(path), exist_ok=True)
        body = body.replace("\r\n", "\n")
        txt = body if name == "settings.bat" else "@echo off\nchcp 65001 >nul\n" + body
        open(path, "w", encoding="utf-8", newline="").write(txt.replace("\n", "\r\n"))
    for sub, fn in (("test_decide", "test_decide_README.md"), ("full_run", "full_run_README.md")):
        shutil.copy(os.path.join(HERE, "handoff_src", fn), os.path.join(out, sub, "README.md"))
    shutil.copy(os.path.join(HERE, "handoff_src", "AGENTS.md"), os.path.join(out, "AGENTS.md"))   # 12/04: AI 도우미 진행 안내
    # README
    kp = os.path.join(HERE, "known_params.json")
    pinfo = "기본값"
    if os.path.exists(kp):
        d = json.load(open(kp, encoding="utf-8"))
        pinfo = f"{d.get('made', '')} 학습, 처음 보는 {d.get('test_seeds', '?')}판: {d.get('summary', '')}"
    rd = open(os.path.join(HERE, "handoff_src", "README.md"), encoding="utf-8").read()
    rd = rd.replace("{MADE}", time.strftime("%Y-%m-%d %H:%M")).replace("{PARAMS}", pinfo)
    open(os.path.join(out, "README.md"), "w", encoding="utf-8").write(rd)
    size = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(out) for f in fs)
    if LITE:
        print(f"만듦: {out}  ({size / 1e6:.0f} MB, 압축 안 함)")
        return
    z = shutil.make_archive(out, "zip", os.path.dirname(out), os.path.basename(out))
    size = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(out) for f in fs)
    print(f"만듦: {out}  ({size / 1e6:.0f} MB)\n압축: {z} ({os.path.getsize(z) / 1e6:.0f} MB)")


if __name__ == "__main__":
    main()
