"""문 열기 신호 (PC 쪽, 12/03). 팀원 문(아두이노 + 모터)의 연결 방식이 정해지면 여기만 고치면 된다.

지원하는 방식 (pc_station.py / exit_station.py 의 옵션):
  --door-serial COM5 [--door-cmd OPEN]   아두이노를 노트북 USB 에 꽂고 시리얼로 글자를 보냄 (115200 이 아니면 --door-baud)
  --door-url http://192.168.137.60/open  문 보드가 와이파이로 주소를 받을 때 (GET)
  아무것도 안 주면 화면에 "문 열기 신호"만 찍음 (사람이 손으로 열기)
"""
import time
import urllib.request


class DoorOpener:
    def __init__(self, serial_port="", cmd="OPEN", baud=9600, url=""):
        self.port, self.cmd, self.baud, self.url = serial_port, cmd, baud, url
        self.ser = None
        if serial_port:
            import serial
            self.ser = serial.Serial(serial_port, baud, timeout=1)
            time.sleep(2.0)                      # 아두이노는 시리얼을 열면 재시작함 -> 기다림

    @classmethod
    def from_args(cls, a):
        return cls(getattr(a, "door_serial", ""), getattr(a, "door_cmd", "OPEN"),
                   getattr(a, "door_baud", 9600), getattr(a, "door_url", ""))

    def open(self):
        if self.ser is not None:
            try:
                self.ser.write((self.cmd + "\n").encode())
                time.sleep(0.3)
                back = self.ser.read(self.ser.in_waiting or 0).decode(errors="replace").strip()
                print(f"[문] 시리얼 {self.port} 에 '{self.cmd}' 보냄" + (f" (답: {back})" if back else ""), flush=True)
                return True
            except Exception as e:
                print("[문] 시리얼 보내기 실패:", e, flush=True)
                return False
        if self.url:
            try:
                with urllib.request.urlopen(self.url, timeout=3) as r:
                    print(f"[문] {self.url} -> {r.status}", flush=True)
                return True
            except Exception as e:
                print("[문] 주소 연결 실패:", e, flush=True)
                return False
        print("[문] 문 열기 신호 (문 연결 없음 -> 손으로 열어 주세요)", flush=True)
        return True


def add_args(ap):
    ap.add_argument("--door-serial", default="", help="문 아두이노 시리얼 포트 (예 COM5)")
    ap.add_argument("--door-cmd", default="OPEN", help="문 열기로 보낼 글자")
    ap.add_argument("--door-baud", type=int, default=9600)
    ap.add_argument("--door-url", default="", help="문 보드 주소 (와이파이일 때)")
