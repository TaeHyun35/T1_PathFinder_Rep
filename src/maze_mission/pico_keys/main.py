# 피코 WH 동물 키 (MicroPython, 12/03). 동물 카드마다 키 스위치 하나씩, 각 키는 따로 핀에 연결.
# Thonny 로 이 파일을 피코에 main.py 로 저장하면 전원 켤 때 자동 실행.
#
# 배선 (키 하나당 선 2개, 저항 필요 없음 - 피코 안의 풀업 사용)
#   키 다리 한쪽 -> 아래 KEYS 의 GP 핀,  다른 쪽 -> GND
#   눌리면 핀이 0 이 됨.
#
# 동작
#   - 눌리는 순간 한 번만 셈 (꾹 누르고 있어도, 판이 떨려도 한 번). 뗀 뒤 RELEASE_MS 지나야 다음 눌림.
#   - USB(Thonny 아래 창)에 "KEY 3 dog 1회" 처럼 찍힘. 피코 LED 가 잠깐 켜짐.
#   - 와이파이 이름을 넣으면 http://<피코IP>/keys 로 눌린 기록을 볼 수 있음 (로봇이 "눌렸나" 확인용).
#     http://<피코IP>/reset 기록 지우기.  비워 두면 와이파이 없이 USB 로만.
import time
from machine import Pin

KEYS = {                 # 핀 번호: 동물 (현장에서 카드 위치에 맞게 바꿈)
    2: "dog",
    3: "panda",
    4: "turtle",
    5: "rabbit",
    6: "giraffe",
    7: "elephant",
}
DEBOUNCE_MS = 30         # 이만큼 계속 눌려 있어야 눌림으로 침 (떨림 무시)
RELEASE_MS = 150         # 뗀 뒤 이만큼 지나야 다음 눌림 받음
WIFI_NAME = ""           # 비우면 와이파이 안 씀
WIFI_PASS = ""           # 비밀번호는 직접 입력

led = Pin("LED", Pin.OUT)
pins = {g: Pin(g, Pin.IN, Pin.PULL_UP) for g in KEYS}
st = {g: {"down": False, "t0": 0, "up_t": 0, "n": 0} for g in KEYS}
log = []                 # [(번호, ms, 동물)] 최근 50개
seq = [0]                # 지금까지 눌린 총 횟수 (PC 가 새 눌림만 가져가게)


def poll():
    now = time.ticks_ms()
    for g, p in pins.items():
        s = st[g]
        pressed = p.value() == 0
        if pressed and not s["down"]:
            if s["t0"] == 0:
                s["t0"] = now
            if (time.ticks_diff(now, s["t0"]) >= DEBOUNCE_MS
                    and time.ticks_diff(now, s["up_t"]) >= RELEASE_MS):
                s["down"] = True
                s["n"] += 1
                seq[0] += 1
                log.append((seq[0], now, KEYS[g]))
                del log[:-50]
                led.value(1)
                print("KEY", g, KEYS[g], s["n"], "회")
        elif not pressed:
            if s["down"]:
                s["up_t"] = now
                led.value(0)
            s["down"], s["t0"] = False, 0


def start_web():
    import network
    import socket
    w = network.WLAN(network.STA_IF)
    w.active(True)
    w.connect(WIFI_NAME, WIFI_PASS)
    for _ in range(40):
        if w.isconnected():
            break
        poll()
        time.sleep(0.25)
    if not w.isconnected():
        print("와이파이 연결 실패 - USB 로만 동작")
        return None
    print("피코 IP:", w.ifconfig()[0])
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", 80))
    s.listen(2)
    s.setblocking(False)
    return s


def serve(srv):
    try:
        c, _ = srv.accept()
    except OSError:
        return
    try:
        c.settimeout(1)
        req = c.recv(512).decode()
        path = req.split(" ")[1] if " " in req else "/"
        if path.startswith("/reset"):
            log.clear()
            for s in st.values():
                s["n"] = 0
        now = time.ticks_ms()
        items = ",".join('{"seq":%d,"animal":"%s","ago_ms":%d}' % (n, a, time.ticks_diff(now, t)) for n, t, a in log)
        body = '{"presses":[%s]}' % items
        c.send("HTTP/1.0 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\n\r\n" + body)
    except Exception as e:
        print("웹 오류:", e)
    finally:
        c.close()


print("동물 키 시작:", ", ".join("GP%d=%s" % (g, a) for g, a in KEYS.items()))
srv = start_web() if WIFI_NAME else None
while True:
    poll()
    if srv:
        serve(srv)
    time.sleep_ms(2)
