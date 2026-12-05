"""탈출구 스테이션 (11/29, 멘토 피드백: 키보드 대신 탈출구 카메라에 손가락으로 숫자 보여 주기).

탈출구 옆 카메라(휴대폰 또는 노트북 USB 웹캠)로 로봇 손가락 개수를 읽어 비밀번호를 만들고,
맞는지 확인해서 로봇에 알려 준다 (POST /result -> 로봇이 "정답입니다, 탈출합니다").
읽기 (--reader):
  yolo (기본, 12/03) = 로봇 손 사진으로 직접 학습한 분류 모델 (tools/out/hand_pose/run/weights/best.pt).
                       MediaPipe 는 로봇 손을 사람 손으로 못 찾아서 바꿈. .venv-ml 로 실행.
  mediapipe          = 사람 손동작 (tools/gestures.py). 사람 손으로 화면 흐름만 시험할 때. .venv 로 실행.
  숫자 1~4, 숫자 사이는 주먹(또는 다 편 손 5).
--save 폴더 를 주면 0.5초마다 사진을 저장 -> 나중에 이 카메라 각도로 다시 학습할 자료.

실행 (yolo 는 .venv-ml, mediapipe 는 .venv. 아래 예시의 .venv 를 .venv-ml 로 바꿔 실행):
  .venv-ml\\Scripts\\python maze_mission\\exit_station.py --src 0 --test --save data\\exit_cam   로봇 없이 읽기 + 사진 저장
  .venv\\Scripts\\python maze_mission\\exit_station.py --src 0                       노트북 웹캠 0번
  .venv\\Scripts\\python maze_mission\\exit_station.py --src http://192.168.137.50:8080/video   휴대폰 (IP Webcam 앱)
  .venv\\Scripts\\python maze_mission\\exit_station.py --src 0 --test             로봇 없이 읽기만 (사람 손으로 시험)
정답: 기본은 로봇이 만든 비밀번호와 비교. --answer 1423 이면 진행자가 정한 번호와 비교.
"""
import argparse
import json
import os
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
DIGIT = {"Point": 1, "Victory": 2, "Three": 3, "Four": 4, "1": 1, "2": 2, "3": 3, "4": 4}
REST = (None, "Fist", "fist", "5")
MODEL = os.path.join(HERE, "models", "hand_pose.pt")      # 12/03: 전달용 폴더면 옆 models/ 에서
if not os.path.exists(MODEL):
    MODEL = os.path.join(HERE, "..", "tools", "out", "hand_pose", "run", "weights", "best.pt")


class YoloReader:
    """로봇 손 모양 분류 (주먹, 1~5). 확신이 conf 보다 낮으면 '모름'(None)"""

    def __init__(self, conf):
        from ultralytics import YOLO
        self.m, self.conf = YOLO(MODEL), conf

    def read(self, f):
        r = self.m.predict(f, imgsz=224, verbose=False)[0]
        i, p = int(r.probs.top1), float(r.probs.top1conf)
        name = self.m.names[i]
        return {"label": name if p >= self.conf else None, "points": [], "prob": p, "raw": name}


class Source:
    """카메라 사진을 계속 받아 두기 (휴대폰 MJPEG/스냅샷 주소 또는 웹캠 번호)"""

    def __init__(self, src):
        self.src, self.frame, self.ok = src, None, False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        if self.src.isdigit() or self.src.endswith("/video") or self.src.startswith("rtsp"):
            cap = cv2.VideoCapture(int(self.src) if self.src.isdigit() else self.src)
            while True:
                ok, f = cap.read()
                if ok:
                    self.frame, self.ok = f, True
                else:
                    time.sleep(0.2)
        else:                                        # 스냅샷 주소 (예: http://폰:8080/shot.jpg)
            while True:
                try:
                    with urllib.request.urlopen(self.src, timeout=2) as r:
                        f = cv2.imdecode(np.frombuffer(r.read(), np.uint8), cv2.IMREAD_COLOR)
                    if f is not None:
                        self.frame, self.ok = f, True
                except Exception:
                    time.sleep(0.3)


def put_text(img, text, xy, size=36, color=(255, 255, 255)):
    """한글 글자 (PIL, 맑은 고딕)"""
    try:
        from PIL import Image, ImageDraw, ImageFont
        font = ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", size)
        pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        ImageDraw.Draw(pil).text(xy, text, font=font, fill=color[::-1], stroke_width=3, stroke_fill=(0, 0, 0))
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)
    except Exception:
        cv2.putText(img, text.encode("ascii", "ignore").decode(), xy, cv2.FONT_HERSHEY_SIMPLEX, size / 30, color, 2)
        return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default="0")
    ap.add_argument("--robot", default="192.168.137.4")
    ap.add_argument("--port", type=int, default=8093)
    ap.add_argument("--answer", default="", help="진행자가 정한 정답 (없으면 로봇이 만든 비밀번호)")
    ap.add_argument("--stable", type=int, default=5, help="같은 숫자를 이만큼 연속 읽어야 확정")
    ap.add_argument("--test", action="store_true", help="로봇 없이 읽기만")
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--reader", default="yolo", choices=["yolo", "mediapipe"])
    ap.add_argument("--conf", type=float, default=0.7, help="yolo: 이보다 확신이 낮으면 숫자로 안 침")
    ap.add_argument("--save", default="", help="사진 저장 폴더 (다시 학습용)")
    from door_open import DoorOpener, add_args
    add_args(ap)
    a = ap.parse_args()
    door = DoorOpener.from_args(a)
    if a.reader == "yolo":
        reader = YoloReader(a.conf)
    else:
        from gestures import GestureReader
        reader = GestureReader()
    if a.save:
        os.makedirs(a.save, exist_ok=True)
    last_save = 0.0
    cam = Source(a.src)
    base = f"http://{a.robot}:{a.port}"
    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    log = open(os.path.join(HERE, "logs", time.strftime("exit_%Y%m%d_%H%M%S.jsonl")), "w", encoding="utf-8")
    state, code, last_poll = ("SHOW_CODE" if a.test else ""), (a.answer or ""), 0.0
    typed, armed, cand, cand_n, rest_n, result, result_t = "", True, None, 0, 0, "", 0.0
    print("탈출구 스테이션 시작:", a.src, "(q = 끝)", flush=True)
    while True:
        now = time.time()
        if not a.test and now - last_poll > 0.3:
            last_poll = now
            try:
                with urllib.request.urlopen(base + "/state", timeout=0.8) as r:
                    st = json.loads(r.read())
                if st["state"] != state:
                    print("로봇 상태:", st["state"], flush=True)
                    if st["state"] == "SHOW_CODE":
                        typed, armed, cand, cand_n = "", True, None, 0
                state = st["state"]
                code = a.answer or st.get("code") or code
            except Exception:
                state = state or ""
        f = cam.frame
        if f is None:
            time.sleep(0.05)
            continue
        f = f.copy()
        if a.save and now - last_save > 0.5:
            last_save = now
            cv2.imwrite(os.path.join(a.save, time.strftime("%H%M%S_") + f"{int(now * 1000) % 1000:03d}.jpg"), f)
        r = reader.read(f)
        label = r["label"] if r else None
        d = DIGIT.get(label)
        if state == "SHOW_CODE":
            if d is not None:
                rest_n = 0
                cand_n = cand_n + 1 if d == cand else 1
                cand = d
                if armed and cand_n >= a.stable:
                    typed += str(d)
                    armed = False
                    print(f"숫자 읽음: {d} -> {typed}", flush=True)
                    log.write(json.dumps({"t": now, "digit": d, "typed": typed}) + "\n")
                    log.flush()
            else:
                cand, cand_n = None, 0
                rest_n += 1
                if rest_n >= 3 and label in REST:   # 주먹/손 없음 -> 다음 숫자 받을 준비
                    armed = True
            need = len(code) if code else 4
            if len(typed) >= need:
                ok = (typed == code) if code else False
                result, result_t = ("맞음 " if ok else "틀림 ") + typed, now
                print(f"비밀번호 {typed} / 정답 {code} -> {'맞음' if ok else '틀림'}", flush=True)
                if ok:
                    door.open()                      # 12/03: 맞으면 문 열기 신호
                log.write(json.dumps({"t": now, "typed": typed, "code": code, "ok": ok}) + "\n")
                log.flush()
                if not a.test:
                    try:
                        req = urllib.request.Request(base + "/result", data=json.dumps({"ok": ok, "typed": typed}).encode(),
                                                     headers={"Content-Type": "application/json"})
                        urllib.request.urlopen(req, timeout=2).read()
                    except Exception as e:
                        print("로봇에 결과 보내기 실패:", e, flush=True)
                typed, armed = "", False
        if not a.no_window:
            if r:
                for (x, y) in r["points"]:
                    cv2.circle(f, (x, y), 4, (0, 255, 120), -1)
            now_txt = ('숫자 ' + str(d)) if d else (label or '모름')
            if r and "prob" in r:
                now_txt += f"  ({r['raw']} {r['prob']:.2f})"
            f = put_text(f, f"지금: {now_txt}", (16, 12), 30)
            f = put_text(f, f"읽은 비밀번호: {' '.join(typed) or '-'}", (16, 52), 38, (80, 220, 255))
            f = put_text(f, f"로봇: {state or '연결 기다림'}", (16, f.shape[0] - 48), 26, (200, 200, 200))
            if result and now - result_t < 6:
                f = put_text(f, result, (16, 100), 56, (80, 255, 80) if result.startswith("맞음") else (80, 80, 255))
            cv2.imshow("탈출구 카메라", f)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break


if __name__ == "__main__":
    main()
