"""웹 수동 운전 (균형추/짐이 떨어지는지 보는 무게 테스트 + 스피커 말하기 확인).

파이에서:  cd ~/maze_home && python3 web_drive.py      (노트북은 3_web_drive.bat)
노트북 브라우저:  http://<파이주소>:8080

- 버튼(또는 키보드 W A S D / Q E)을 누르고 있는 동안만 움직임. 0.5초 동안 명령이 없으면 서서히 멈춤
  (와이파이가 끊겨도 멈춤).
- 급정지 버튼 = 램프 없이 바로 0 (짐이 버티는지 볼 때).
- 말하기는 브라우저(노트북)가 함 -> 노트북 소리 출력 = 블루투스 스피커. 미션 때와 같은 경로.
- STOP_robot.bat (/tmp/robot_stop) 도 그대로 먹음.
표준 라이브러리만 씀 (flask 없음).
"""
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, os.path.expanduser("~"))       # Raspbot_Lib (stop.py 와 같은 방식)
from common import load_config                     # noqa: E402
from drive import EStop, RaspbotCar                # noqa: E402

PORT = 8080
HOLD_S = 0.5
MAX_V, MAX_W_DEG = 0.30, 90.0                      # 페이지에서 더 크게 보내도 여기서 자름

BASE = dict(load_config()["drive"])
car = RaspbotCar(dict(BASE))
lock = threading.Lock()
st = {"cmd": (0.0, 0.0, 0.0), "t": 0.0, "hard": 0, "estop": False, "k": 1.0}
K_MAX = 2.0                                        # 바퀴 힘 배율 최대 (짐 때문에 끌릴 때 올려 봄)
# 배율은 "속도 -> 바퀴 세기" 계산에 넣음 (speed_fwd/side/rot 를 k 로 나눔). 미션 설정을 고칠 때와 같은 방식.
# (car.boost 로 곱하면 min_lin_power 끊어서 가기가 먼저 정해져서 뚝뚝 끊김이 안 없어짐)


def apply_k(k):
    for n in ("speed_fwd", "speed_side", "speed_rot_deg"):
        car.cfg[n] = BASE[n] / k


def wheel_power(vx, vy):
    """앞/옆 바퀴 세기와 끊어서 가는지 (상태 표시용)"""
    c = car.cfg
    px, py = vx / c["speed_fwd"] * c["power_ref"], vy / c["speed_side"] * c["power_ref"]
    mp = c.get("min_lin_power", 0)
    pul = any(8 <= abs(v) < mp for v in (px, py))
    return round(max(abs(px), abs(py))), pul


def loop():
    while True:
        with lock:
            vx, vy, w = st["cmd"]
            if time.time() - st["t"] > HOLD_S:
                vx = vy = w = 0.0
            try:
                if not st["estop"]:
                    apply_k(st["k"])
                    car.drive(vx, vy, w)
            except EStop:
                st["estop"] = True
                car.stop()
        time.sleep(0.05)


PAGE = r"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>수동 운전 · 무게 테스트</title>
<style>
body{font-family:system-ui,"Malgun Gothic",sans-serif;margin:0;padding:16px;background:#f4f4f2;color:#222;max-width:560px;margin:auto}
h1{font-size:20px;margin:4px 0 12px}
.card{background:#fff;border-radius:10px;padding:14px;margin-bottom:12px;box-shadow:0 1px 3px #0002}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
button{font-size:18px;padding:18px 0;border:0;border-radius:8px;background:#e3e6ea;cursor:pointer;user-select:none;touch-action:none}
button.on{background:#2f6fd6;color:#fff}
#hard{background:#c62828;color:#fff;font-weight:700;width:100%;padding:20px 0;font-size:20px}
.row{display:flex;gap:8px;align-items:center;margin:8px 0}
.speeds button{flex:1;padding:10px 0;font-size:16px}
#status{font-size:15px;color:#444}
input[type=text]{flex:1;font-size:16px;padding:10px;border:1px solid #ccc;border-radius:6px}
.tts button{padding:10px 14px;font-size:16px}
small{color:#666}
</style></head><body>
<h1>수동 운전 · 무게 테스트</h1>
<div class="card">
 <div class="row speeds"><span>속도</span>
  <button data-lv="0.10,30">1 느림</button><button data-lv="0.18,50">2 보통</button><button data-lv="0.25,70">3 빠름</button></div>
 <div class="row"><span>바퀴 힘 ×</span><input id="k" type="range" min="1" max="2" step="0.1" value="1" style="flex:1"><b id="kv">1.0</b></div>
 <p><small>끌리는 느낌이면 0.1씩 올려 보세요. 잘 맞는 값을 알려 주시면 미션 설정에 넣어 드립니다.</small></p>
 <div class="pad">
  <button data-d="0,0,1">⟲ 회전 (Q)</button><button data-d="1,0,0">▲ 앞 (W)</button><button data-d="0,0,-1">⟳ 회전 (E)</button>
  <button data-d="0,1,0">◀ 옆 (A)</button><button data-d="0,0,0">■ 멈춤</button><button data-d="0,-1,0">▶ 옆 (D)</button>
  <span></span><button data-d="-1,0,0">▼ 뒤 (S)</button><span></span>
 </div>
 <p><small>누르고 있는 동안만 움직임. 손 떼면 서서히 멈춤.</small></p>
 <button id="hard">급정지 (스페이스)</button>
 <p id="status">연결 중…</p>
</div>
<div class="card tts">
 <b>스피커 말하기 (노트북 → 블루투스 스피커)</b>
 <div class="row"><input id="say" type="text" value="기린을 발견했습니다, 숫자는 4입니다"><button id="sayb">말하기</button></div>
 <div class="row"><button class="q">비밀번호 입력 위치를 발견했습니다</button><button class="q">탈출했습니다</button></div>
 <small id="voice"></small><br><small id="awake">첫 말하기 때 스피커를 깨워 둡니다 (처음 한 번만 1초 늦게 나옴)</small>
</div>
<script>
let lv=[0.10,30], dir=[0,0,0], held=null;
const $=s=>document.querySelector(s);
function setLv(b){document.querySelectorAll('.speeds button').forEach(x=>x.classList.toggle('on',x===b));lv=b.dataset.lv.split(',').map(Number)}
setLv(document.querySelector('.speeds button'));
document.querySelectorAll('.speeds button').forEach(b=>b.onclick=()=>setLv(b));
function send(){const r=Math.PI/180;
 return fetch(`/cmd?vx=${dir[0]*lv[0]}&vy=${dir[1]*lv[0]}&w=${dir[2]*lv[1]*r}&k=${$('#k').value}`).then(r=>r.json()).then(s=>{
  $('#status').textContent=s.estop?'비상 정지됨 (STOP_robot) - 프로그램을 다시 켜세요':`연결됨 · ${dir.some(v=>v)?'움직이는 중':'멈춤'} · 힘 ×${s.k.toFixed(1)} · 바퀴 세기 ${s.pw}${s.pulse?' (끊어서 가는 중 - 힘을 올리세요)':''} · 급정지 ${s.hard}회`;
 }).catch(()=>$('#status').textContent='연결 끊김 (로봇은 0.5초 뒤 스스로 멈춤)')}
setInterval(send,100);
$('#k').oninput=()=>$('#kv').textContent=(+$('#k').value).toFixed(1);
function press(d,el){dir=d;held=el;document.querySelectorAll('.pad button').forEach(x=>x.classList.toggle('on',x===el&&d.some(v=>v)))}
function release(){dir=[0,0,0];held=null;document.querySelectorAll('.pad button').forEach(x=>x.classList.remove('on'))}
document.querySelectorAll('.pad button').forEach(b=>{const d=b.dataset.d.split(',').map(Number);
 b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);press(d,b)};b.onpointerup=release;b.onpointercancel=release;});
function hard(){release();fetch('/hard')}
$('#hard').onclick=hard;
const K={w:[1,0,0],s:[-1,0,0],a:[0,1,0],d:[0,-1,0],q:[0,0,1],e:[0,0,-1],arrowup:[1,0,0],arrowdown:[-1,0,0],arrowleft:[0,0,1],arrowright:[0,0,-1]};
let down=null;
addEventListener('keydown',e=>{if(e.target.tagName==='INPUT')return;const k=e.key.toLowerCase();
 if(k===' '){e.preventDefault();hard();return}
 if('123'.includes(k)){setLv(document.querySelectorAll('.speeds button')[+k-1]);return}
 if(K[k]){e.preventDefault();down=k;press(K[k],document.querySelector(`[data-d="${K[k].join(',')}"]`))}});
addEventListener('keyup',e=>{if(e.key.toLowerCase()===down){down=null;release()}});
addEventListener('blur',release);
// 말하기: 노트북 브라우저 TTS -> 노트북 소리 출력 (블루투스 스피커를 노트북 출력으로)
function ko(){return speechSynthesis.getVoices().filter(v=>v.lang.startsWith('ko'))}
// 블루투스 스피커는 조용하면 잠들고, 깨는 동안(0.5~1초) 앞소리가 잘림 -> 안 들리는 아주 작은 소리를 계속 틀어 깨워 둠
let ac=null;
function keepAwake(){if(ac)return false;ac=new AudioContext();const n=ac.sampleRate*2,b=ac.createBuffer(1,n,ac.sampleRate),d=b.getChannelData(0);
 for(let i=0;i<n;i++)d[i]=(Math.random()*2-1)*0.0005;const s=ac.createBufferSource();s.buffer=b;s.loop=true;s.connect(ac.destination);s.start();
 $('#awake').textContent='스피커 깨워 두는 중 (안 들리는 소리)';return true}
function speak(t){const first=keepAwake();speechSynthesis.cancel();const u=new SpeechSynthesisUtterance(t);u.lang='ko-KR';
 const v=ko();if(v.length)u.voice=v.find(x=>/Heami/i.test(x.name))||v[0];setTimeout(()=>speechSynthesis.speak(u),first?1000:0)}
function showVoice(){const v=ko();$('#voice').textContent=v.length?`목소리: ${(v.find(x=>/Heami/i.test(x.name))||v[0]).name}`:'한국어 목소리를 못 찾음 (Edge/Chrome 로 열기)'}
speechSynthesis.onvoiceschanged=showVoice;showVoice();
$('#sayb').onclick=()=>speak($('#say').value);
document.querySelectorAll('.q').forEach(b=>b.onclick=()=>speak(b.textContent));
</script></body></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, body, ctype="application/json"):
        b = body.encode()
        self.send_response(200)
        self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Content-Length", str(len(b)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/":
            return self._send(PAGE, "text/html")
        if u.path == "/cmd":
            q = parse_qs(u.query)
            try:
                vx, vy, w = (float(q.get(k, ["0"])[0]) for k in ("vx", "vy", "w"))
                kk = float(q.get("k", ["1"])[0])
            except ValueError:
                vx = vy = w = 0.0
                kk = 1.0
            if not all(math.isfinite(v) for v in (vx, vy, w)):
                vx = vy = w = 0.0
            wm = math.radians(MAX_W_DEG)
            with lock:
                st["cmd"] = (max(-MAX_V, min(MAX_V, vx)), max(-MAX_V, min(MAX_V, vy)), max(-wm, min(wm, w)))
                st["t"] = time.time()
                st["k"] = max(1.0, min(K_MAX, kk)) if math.isfinite(kk) else 1.0
        elif u.path == "/hard":
            with lock:
                st["cmd"], st["t"] = (0.0, 0.0, 0.0), 0.0
                car.stop()                         # 램프 없이 바로 0
                st["hard"] += 1
        else:
            self.send_error(404)
            return
        with lock:
            pw, pul = wheel_power(*st["cmd"][:2])
            self._send(json.dumps({"hard": st["hard"], "estop": st["estop"], "k": st["k"], "pw": pw, "pulse": pul}))


def main():
    threading.Thread(target=loop, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), H)
    print(f"웹 수동 운전: http://<파이주소>:{PORT}   끝: Ctrl+C", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        with lock:
            st["cmd"], st["t"] = (0.0, 0.0, 0.0), 0.0
        try:
            car.soft_stop(0.8)
        except EStop:
            car.stop()
        print("멈춤. 끝")


if __name__ == "__main__":
    main()
