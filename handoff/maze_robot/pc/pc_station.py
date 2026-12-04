"""PC 스테이션 (노트북/PC). 로봇(파이) 미션과 짝으로 돈다. PC 가 로봇에게 먼저 연결하는 방식 (PC 쪽 서버 없음).

하는 일
  1) 음성(또는 글)으로 찾을 동물 순서를 받아 로봇에 보냄
  2) 로봇 카메라 사진을 받아 카드 찾기 (YOLO, 11/26 실제 추가 학습 모델) -> 결과를 로봇에 보냄 + 기록 (지도에 찍기용)
  3) 로봇이 남긴 대사를 꺼내 스피커로 말하기 (윈도우 한국어 목소리 Heami)
  4) 블루투스 키보드로 눌린 키(F1~F4 = 1~4, 숫자키도 됨)를 모아 정답과 비교 -> 결과를 로봇에 보냄
  5) 12/03 동물 키 방식: 피코(pico_keys)의 키 눌림을 받아 로봇에 바로 알림(로봇이 '눌렸다' 확인하고 물러남),
     말한 순서와 같게 다 눌리면 결과를 로봇에 보내고 문 열기 신호 (door_open.py)
       --keys-serial COM4               피코를 이 PC 에 USB 로 꽂았을 때
       --keys-url http://<피코IP>/keys  피코가 와이파이일 때
       --door-serial COM5 / --door-url ...   문 열기 (없으면 화면에만 표시)

실행 (.venv-ml):
  python maze_mission\\pc_station.py --voice                 마이크로 "기린, 강아지, 코끼리 순서로 찾아 줘"
  python maze_mission\\pc_station.py --order 기린,강아지,코끼리
키 입력을 받으려면 이 창이 앞에 있어야 한다 (로봇이 누르는 키가 이 창으로 들어옴). q = 끝
"""
import argparse
import json
import msvcrt
import os
import queue
import re
import subprocess
import threading
import time
import urllib.request

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CLASSES = ["dog", "panda", "turtle", "rabbit", "giraffe", "elephant", "num1", "num2", "num3", "num4"]
KO2EN = [("강아지", "dog"), ("멍멍이", "dog"), ("개", "dog"), ("판다", "panda"), ("거북이", "turtle"), ("거북", "turtle"),
         ("토끼", "rabbit"), ("기린", "giraffe"), ("코끼리", "elephant")]
FKEYS = {59: "1", 60: "2", 61: "3", 62: "4"}
# 12/04: 피코 대신 키보드로 동물 키 눌림 넣기 (g 기린, t 거북이, p 판다, b 토끼(bunny), d 강아지, e 코끼리)
LETTER_KEYS = {"g": "giraffe", "t": "turtle", "p": "panda", "b": "rabbit", "d": "dog", "e": "elephant"}         # msvcrt: F1~F4 는 0 또는 224 다음에 이 값


def parse_order(text):
    """문장에서 동물 이름을 나온 순서대로 (중복 없이)"""
    hits = []
    for ko, en in KO2EN:
        for m in re.finditer(ko, text):
            hits.append((m.start(), len(ko), en))
    hits.sort(key=lambda h: (h[0], -h[1]))
    out, last_end = [], -1
    for pos, ln, en in hits:
        if pos < last_end:                  # "강아지" 안의 "개" 같은 겹침 무시
            continue
        last_end = pos + ln
        if en not in out:
            out.append(en)
    return out


HINT = "강아지, 판다, 거북이, 토끼, 기린, 코끼리 순서로 찾아 줘."


def qwen_asr(audio):
    """12/04: Qwen3-ASR 0.6B (11/7 비교 시험에서 Whisper 보다 정확: 힌트를 주면 14문장 중 13).
    전달용 폴더면 옆 models/qwen3-asr-0.6b 에서 (인터넷 없이). GPU 있으면 GPU, 없으면 CPU."""
    import torch
    from qwen_asr import Qwen3ASRModel
    local = os.path.join(HERE, "models", "qwen3-asr-0.6b")
    if not os.path.exists(local):
        os.environ.setdefault("HF_HOME", "D:/aihand-ml/hf-cache")
        os.environ.setdefault("HF_HUB_OFFLINE", "1")
        local = "Qwen/Qwen3-ASR-0.6B"
    gpu = torch.cuda.is_available()
    if _ASR.get("qwen") is None:                 # 12/04: 한 번만 불러옴 (CPU 에서 오래 걸림)
        _ASR["qwen"] = Qwen3ASRModel.from_pretrained(local, dtype=torch.bfloat16 if gpu else torch.float32, device_map="cuda:0" if gpu else "cpu")
    return _ASR["qwen"].transcribe((audio, 16000), context=HINT, language="Korean")[0].text


_ASR = {}


def is_hint_echo(text):
    """12/04: 조용할 때 모델이 힌트 문장을 그대로 내놓음 -> 못 들은 것으로"""
    n = lambda t: re.sub(r"[\s,.!?]", "", t)
    return bool(text) and n(text) == n(HINT)


def listen(secs=6.0, asr="qwen"):
    import numpy as np
    import sounddevice as sd
    if asr == "qwen" and _ASR.get("qwen") is None:          # 12/04: 모델을 먼저 불러온 뒤 "말해 주세요"
        print("[음성] 음성 모델 불러오는 중... (처음 한 번, 30초쯤)", flush=True)
        try:
            qwen_asr(np.zeros(8000, np.float32))
        except Exception as e:
            print(f"[음성] Qwen3-ASR 불러오기 실패 ({type(e).__name__}) -> Whisper 로", flush=True)
            asr = "whisper"
    for k in (3, 2, 1):
        print(f"[음성] {k}...", flush=True)
        time.sleep(0.7)
    print(f"\n========== 지금 말하세요 ({secs:.0f}초) ==========\n  예: 기린, 판다, 거북이, 토끼 순서로 찾아 줘", flush=True)
    a = sd.rec(int(secs * 16000), samplerate=16000, channels=1, dtype="float32")
    sd.wait()
    lvl = float(np.sqrt(np.mean(a[:, 0] ** 2)))
    print(f"[음성] 녹음 끝 (소리 크기 {lvl:.4f}). 알아듣는 중...", flush=True)
    if lvl < 0.002:
        print("[음성] 소리가 거의 안 들림 (마이크 확인)", flush=True)
        return ""
    if asr == "qwen":
        try:
            t0 = time.time()
            text = qwen_asr(a[:, 0]).strip()
            print(f"[음성] Qwen3-ASR ({time.time() - t0:.1f}초) 들은 말: {text}", flush=True)
            return text
        except Exception as e:
            print(f"[음성] Qwen3-ASR 실패 ({type(e).__name__}: {str(e)[:120]}) -> Whisper 로", flush=True)
    import whisper
    wdir = os.path.join(HERE, "models", "whisper")          # 12/03: 전달용 폴더에 모델을 같이 넣음 (인터넷 없이)
    m = whisper.load_model("small", download_root=wdir if os.path.exists(os.path.join(wdir, "small.pt")) else None)
    r = m.transcribe(a[:, 0], language="ko", initial_prompt=HINT)
    text = r["text"].strip()
    print(f"[음성] 들은 말: {text}", flush=True)
    return text


class Speaker(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.q = queue.Queue()

    def run(self):
        while True:
            text = self.q.get()
            # 12/04: SunHi(밝게) 미리 만든 소리 -> 없으면 인터넷으로 만들기 -> 안 되면 Heami. 앞 0.8초 쉼 (블루투스 앞소리 잘림)
            import voice
            try:
                voice.say(text)
            except Exception as e:
                print(f"말하기 실패: {e}")


class Station:
    def __init__(self, a):
        self.a, self.base = a, f"http://{a.robot}:{a.port}"
        self.speaker = Speaker()
        self.speaker.start()
        self.state, self.code, self.buf = "", "", ""
        self.stop = False
        self.order, self.kseq = [], []           # 12/03: 말한 순서, 지금까지 눌린 동물 키
        from door_open import DoorOpener
        self.door = DoorOpener.from_args(a)
        name = time.strftime("station_%Y%m%d_%H%M%S")
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        self.det_log = open(os.path.join(HERE, "logs", name + "_detect.jsonl"), "w", encoding="utf-8")
        print("기록:", self.det_log.name, flush=True)

    def get(self, path, timeout=2):
        with urllib.request.urlopen(self.base + path, timeout=timeout) as r:
            return r.read(), r.headers

    def post(self, path, obj):
        req = urllib.request.Request(self.base + path, data=json.dumps(obj).encode(), headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=2) as r:
            return r.read()

    def detect_loop(self):
        from ultralytics import YOLO
        m = YOLO(self.a.model)
        last_ts = None
        while not self.stop:
            try:
                b, h = self.get("/frame.jpg")
                ts = float(h.get("X-Time", "0"))
                img = cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR)
                if img is None or ts == last_ts:
                    time.sleep(0.05)
                    continue
                last_ts = ts
                r = m.predict(img, conf=self.a.conf, verbose=False)[0]
                dets = [[CLASSES[int(x.cls)], round(float(x.conf), 3), *[round(v, 1) for v in x.xyxy[0].tolist()]] for x in r.boxes]
                rec = {"ts": ts, "w": img.shape[1], "h": img.shape[0], "dets": dets}
                self.post("/dets", rec)
                self.det_log.write(json.dumps(rec) + "\n")
                self.det_log.flush()
            except Exception:
                time.sleep(0.3)
            time.sleep(0.12)

    def outbox_loop(self):
        while not self.stop:
            try:
                o = json.loads(self.get("/outbox")[0])
                for line in o.get("say", []):
                    print(f"\n[로봇] {line}", flush=True)
                    self.speaker.q.put(line)
                if o.get("state") != self.state:
                    self.state = o.get("state", "")
                    print(f"\n[상태] {self.state}", flush=True)
                if o.get("code") and o["code"] != self.code:
                    self.code, self.buf = o["code"], ""
                    print(f"[비밀번호] 로봇이 누를 번호 {self.code} (키 입력을 기다림)", flush=True)
                if o.get("virtual"):                 # 가상 누르기: 로봇 대신 입력
                    print(f"[가상 누르기] {o['virtual']}", flush=True)
                    self.code = self.code or o["virtual"]
                    for ch in o["virtual"]:
                        self.key(ch)
            except Exception:
                pass
            time.sleep(0.3)

    def key(self, ch):
        if not self.code:
            print(f"\n(키 {ch} - 아직 누를 차례 아님)", flush=True)
            return
        self.buf += ch
        print(f"\r[키보드] 눌린 키: {self.buf}", end="", flush=True)
        if len(self.buf) >= len(self.code):
            ok = self.buf == (self.a.answer or self.code)          # 정답을 따로 주면(진행자) 그걸로, 아니면 로봇 번호와 비교
            print(f"\n[확인] 눌린 {self.buf} / 정답 {self.code} -> {'맞음' if ok else '틀림'}", flush=True)
            try:
                self.post("/result", {"ok": ok, "typed": self.buf})
            except Exception as e:
                print("결과 보내기 실패:", e)
            self.buf = ""
            if ok:
                self.code = ""

    # ---------- 12/03 동물 키 (피코) ----------
    def keys_loop(self):
        if self.a.keys_serial:
            import serial
            ser = serial.Serial(self.a.keys_serial, 115200, timeout=0.5)
            print(f"[키] 피코 USB {self.a.keys_serial} 연결", flush=True)
            while not self.stop:
                line = ser.readline().decode(errors="replace").strip()
                if line.startswith("KEY "):              # "KEY 3 panda 1 회"
                    parts = line.split()
                    if len(parts) >= 3:
                        self.animal_key(parts[2])
            return
        last = None
        while not self.stop:
            try:
                with urllib.request.urlopen(self.a.keys_url, timeout=1.5) as r:
                    pr = json.loads(r.read()).get("presses", [])
                if last is None:                          # 처음: 예전 기록은 건너뜀
                    last = max([p["seq"] for p in pr], default=0)
                for p in pr:
                    if p["seq"] > last:
                        last = p["seq"]
                        self.animal_key(p["animal"])
            except Exception:
                time.sleep(0.5)
            time.sleep(0.1)

    def animal_key(self, animal):
        print(f"\n[키] {animal} 눌림", flush=True)
        try:
            self.post("/key", {"animal": animal})
        except Exception as e:
            print("  로봇에 키 알리기 실패:", e, flush=True)
        if not self.order:
            return
        self.kseq.append(animal)
        print(f"[키] 지금까지 {self.kseq} / 말한 순서 {self.order}", flush=True)
        if len(self.kseq) >= len(self.order):
            ok = self.kseq == self.order
            print(f"[확인] {'맞음' if ok else '틀림'}", flush=True)
            try:
                self.post("/result", {"ok": ok, "typed": ",".join(self.kseq)})
            except Exception as e:
                print("결과 보내기 실패:", e, flush=True)
            if ok:
                self.door.open()
            self.kseq = []

    def run(self):
        if self.a.voice:                          # 12/04: 잘못 들은 순서가 로봇에 가지 않게 -> 사람이 확인 (Enter)
            order = []
            for _ in range(10):
                text = listen(asr=self.a.asr)
                if is_hint_echo(text):
                    print("[음성] 아무 말도 못 들음 (힌트 문장만 나옴) -> 다시", flush=True)
                    continue
                order = parse_order(text)
                if not order:
                    print("[음성] 동물 이름을 못 알아들음 -> 다시", flush=True)
                    continue
                ko = {v: k for k, v in reversed(KO2EN)}
                print(f"\n[순서] {', '.join(ko.get(x, x) for x in order)}  ({len(order)}마리)", flush=True)
                print("  맞으면 Enter (로봇에 보냄) / 다시 말하려면 r", flush=True)
                c = msvcrt.getwch()
                if c in ("\r", "\n"):
                    break
                order = []
        else:
            order = parse_order(self.a.order)
        self.order = order
        if not order:
            print("동물 이름을 못 알아들음 -> --order 기린,강아지,코끼리 로 다시", flush=True)
            return
        print("[순서]", order, flush=True)
        loops = [self.detect_loop, self.outbox_loop]
        if self.a.keys_serial or self.a.keys_url:
            loops.append(self.keys_loop)
        for t in loops:
            threading.Thread(target=t, daemon=True).start()
        while True:
            try:
                self.post("/order", {"order": order})
                break
            except Exception:
                print("로봇 미션에 연결 중...", flush=True)
                time.sleep(1.0)
        print("로봇에 순서 보냄. 이 창을 앞에 두세요 (키 입력 받기). q = 끝", flush=True)
        print("피코 없이 시험: 로봇이 판을 밀면 그 동물 글자키 -> g 기린, t 거북이, p 판다, b 토끼, d 강아지, e 코끼리 / o 문 신호 / r 기록 지움", flush=True)
        while True:
            if msvcrt.kbhit():
                c = msvcrt.getwch()
                if c in ("\x00", "\xe0"):
                    k = ord(msvcrt.getwch())
                    if k in FKEYS:
                        self.key(FKEYS[k])
                elif c.lower() in LETTER_KEYS:            # 12/04: 피코 없이 시험 - 로봇이 판을 밀 때 사람이 그 동물 글자키
                    self.animal_key(LETTER_KEYS[c.lower()])
                elif c in "1234":
                    self.key(c)
                elif c.lower() == "r":
                    self.kseq = []
                    print("\n[키] 눌린 기록 지움", flush=True)
                elif c.lower() == "o":
                    self.door.open()
                elif c.lower() == "q":
                    break
            time.sleep(0.01)
        self.stop = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", default="192.168.137.4")
    ap.add_argument("--port", type=int, default=8093)
    ap.add_argument("--voice", action="store_true")
    ap.add_argument("--asr", default="qwen", choices=["qwen", "whisper"], help="음성 인식: qwen = Qwen3-ASR 0.6B (기본, 더 정확), whisper = 예전 것")
    ap.add_argument("--order", default="")
    _m = os.path.join(HERE, "models", "animal_cards.pt")      # 12/03: 전달용 폴더면 옆 models/ 에서
    ap.add_argument("--model", default=_m if os.path.exists(_m) else "D:/aihand-ml/runs/animal_real/weights/best.pt")
    ap.add_argument("--conf", type=float, default=0.5)
    ap.add_argument("--answer", default="", help="진짜 정답 비밀번호 (진행자가 정함). 없으면 로봇이 만든 번호와 비교")
    ap.add_argument("--keys-serial", default="", help="12/03 동물 키 피코 USB 포트 (예 COM4)")
    ap.add_argument("--keys-url", default="", help="12/03 동물 키 피코 주소 http://<피코IP>/keys")
    from door_open import add_args
    add_args(ap)
    a = ap.parse_args()
    if not a.voice and not a.order:
        ap.error("--voice 또는 --order 가 필요")
    Station(a).run()


if __name__ == "__main__":
    main()
