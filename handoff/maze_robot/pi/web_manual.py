"""12/04 수동 촬영용 웹 조종: 움직이기/회전 + 손(주먹/검지) + 말하기(SunHi 목소리) 버튼.

파이에서:  cd ~/maze_home && ~/handenv/bin/python web_manual.py      (손은 블루투스라 handenv)
노트북 브라우저:  http://<파이주소>:8080      (노트북은 5_manual_film.bat)

- 누르고 있는 동안만 움직임 (W A S D 앞/옆, Q E 회전). 0.5초 명령 없으면 서서히 멈춤 (와이파이 끊겨도 멈춤).
- 스페이스 = 급정지.  F = 주먹,  I = 검지 펴기 (hand.push_index 도, 기본 150).  켜질 때 손은 주먹.
- 말하기: ~/maze_home/voice/ 의 mp3 (노트북 pc/voice.py 로 미리 만든 SunHi 밝게) 를 브라우저가 틂
  -> 노트북 소리 출력 = 블루투스 스피커. mp3 가 없는 문장은 브라우저 목소리로.
- STOP_robot.bat (/tmp/robot_stop) 도 그대로 먹음.  --no-hand = 손 없이.
"""
import hashlib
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

HERE = os.path.dirname(os.path.abspath(__file__))
VDIR = os.path.join(HERE, "voice")
PORT = 8080
HOLD_S = 0.5
MAX_V, MAX_W_DEG = 0.30, 90.0
K_MAX = 2.0

CFG = load_config()
BASE = dict(CFG["drive"])
car = RaspbotCar(dict(BASE))
lock = threading.Lock()
st = {"cmd": (0.0, 0.0, 0.0), "t": 0.0, "hard": 0, "estop": False, "k": 1.0, "kr": 2.0, "hand": "없음"}
KR_MAX = 3.0                                        # 회전 힘 배율 (회전 세기 20 아래면 끊어서 돎)
hand = None
hand_lock = threading.Lock()


def apply_k(k, kr):
    for n in ("speed_fwd", "speed_side"):
        car.cfg[n] = BASE[n] / k
    car.cfg["speed_rot_deg"] = BASE["speed_rot_deg"] / kr      # 12/04: 회전만 따로 힘 올림


def set_hand(pose):
    """pose: fist / index / open"""
    if hand is None:
        return "손 없음"
    hc = CFG["hand"]
    with hand_lock:
        try:
            if pose == "index":
                p = list(hc.get("curl", [130, 20, 20, 20, 20]))
                p[1] = hc.get("push_index", hc["open"][1])
                hand.send(p)
                st["hand"] = f"검지 ({p[1]}도)"
            elif pose == "open":
                hand.open()
                st["hand"] = "펴기"
            else:
                hand.digit(0)
                st["hand"] = "주먹"
        except Exception as e:
            st["hand"] = f"실패: {e}"
    return st["hand"]


def loop():
    while True:
        with lock:
            vx, vy, w = st["cmd"]
            if time.time() - st["t"] > HOLD_S:
                vx = vy = w = 0.0
            try:
                if not st["estop"]:
                    apply_k(st["k"], st["kr"])
                    car.drive(vx, vy, w)
            except EStop:
                st["estop"] = True
                car.stop()
        time.sleep(0.05)


def vpath(text):
    return os.path.join(VDIR, hashlib.sha1(text.strip().encode("utf-8")).hexdigest()[:16] + ".mp3")


ANIMALS = [("기린", "1"), ("거북이", "3"), ("판다", "2"), ("토끼", "4")]     # 12/04 배치


def josa(w, a="을", b="를"):
    c = ord(w[-1]) - 0xAC00
    return a if 0 <= c < 11172 and c % 28 else b


FIXED = ["동물 키 탈출 시연을 시작합니다", "카드를 모두 찾았습니다, 출발점으로 돌아갑니다", "키가 안 눌렸습니다, 다시 누르겠습니다",
         "말씀하신 동물 앞에 모두 다녀왔습니다", "탈출구로 갑니다", "탈출구에 도착했습니다, 문이 열리기를 기다립니다",
         "정답입니다, 문이 열리면 탈출합니다", "문이 열렸습니다, 탈출 성공입니다", "탈출했습니다", "누른 순서가 틀렸다고 합니다"]


def page():
    ani = json.dumps(ANIMALS, ensure_ascii=False)
    fixed = json.dumps(FIXED, ensure_ascii=False)
    return PAGE.replace("__ANIMALS__", ani).replace("__FIXED__", fixed)


PAGE = r"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>수동 촬영 조종</title>
<style>
body{font-family:system-ui,"Malgun Gothic",sans-serif;margin:0;padding:12px;background:#f4f4f2;color:#222}
.wrap{display:grid;grid-template-columns:minmax(300px,440px) 1fr;gap:12px;max-width:1100px;margin:auto}
@media(max-width:800px){.wrap{grid-template-columns:1fr}}
h1{font-size:19px;margin:4px 0 10px}
h2{font-size:15px;margin:2px 0 8px}
.card{background:#fff;border-radius:10px;padding:12px;margin-bottom:12px;box-shadow:0 1px 3px #0002}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
button{font-size:16px;padding:14px 0;border:0;border-radius:8px;background:#e3e6ea;cursor:pointer;user-select:none;touch-action:none}
button.on{background:#2f6fd6;color:#fff}
#hard{background:#c62828;color:#fff;font-weight:700;width:100%;padding:16px 0;font-size:18px;margin-top:8px}
.row{display:flex;gap:6px;align-items:center;margin:6px 0;flex-wrap:wrap}
.row button{flex:1;padding:10px 8px;font-size:15px}
.hand button{padding:16px 0;font-size:17px}
#hfist.on,#hidx.on{background:#2e7d32;color:#fff}
.say button{text-align:left;padding:9px 10px;font-size:14px;background:#eef3fb}
.say button.playing{background:#ffe08a}
select{font-size:15px;padding:6px}
input[type=text]{flex:1;font-size:15px;padding:8px;border:1px solid #ccc;border-radius:6px}
small,#status{color:#555;font-size:13px}
</style></head><body>
<h1>수동 촬영 조종</h1>
<div class="wrap"><div>
<div class="card">
 <div class="row"><span>속도</span><button data-lv="0.10,30" class="lv">1 느림</button><button data-lv="0.18,50" class="lv">2 보통</button><button data-lv="0.25,70" class="lv">3 빠름</button></div>
 <div class="row"><span>바퀴 힘 ×</span><input id="k" type="range" min="1" max="2" step="0.1" value="1" style="flex:1"><b id="kv">1.0</b></div>
 <div class="row"><span>회전 힘 ×</span><input id="kr" type="range" min="1" max="3" step="0.1" value="2" style="flex:1"><b id="krv">2.0</b></div>
 <div class="pad">
  <button data-d="0,0,1">⟲ 회전 Q</button><button data-d="1,0,0">▲ 앞 W</button><button data-d="0,0,-1">⟳ 회전 E</button>
  <button data-d="0,1,0">◀ 옆 A</button><button data-d="0,0,0">■ 멈춤</button><button data-d="0,-1,0">▶ 옆 D</button>
  <span></span><button data-d="-1,0,0">▼ 뒤 S</button><span></span>
 </div>
 <button id="hard">급정지 (스페이스)</button>
 <p id="status">연결 중…</p>
</div>
<div class="card hand"><h2>손</h2>
 <div class="row"><button id="hfist">✊ 주먹 (F)</button><button id="hidx">☝ 검지 펴기 (I)</button></div>
 <small id="hst">손: -</small>
</div>
</div><div>
<div class="card say"><h2>말하기 (블루투스 스피커)</h2>
 <div class="row"><span>순서</span><select class="o"></select><select class="o"></select><select class="o"></select><select class="o"></select></div>
 <div class="row" id="orderbtns"></div>
 <div id="fixed1"></div>
 <h2 style="margin-top:10px">동물별</h2>
 <div id="ani"></div>
 <div id="fixed2"></div>
 <div class="row"><input id="free" type="text" placeholder="직접 쓰기 (미리 만든 소리가 없으면 브라우저 목소리)"><button id="freeb" style="flex:0 0 80px">말하기</button></div>
 <small id="voice">첫 말하기 때 스피커를 깨워 둡니다 (처음 한 번 1초 늦게 나옴)</small>
</div>
</div></div>
<script>
const ANI=__ANIMALS__, FIXED=__FIXED__;
const $=s=>document.querySelector(s);
let lv=[0.10,30],dir=[0,0,0];
function setLv(b){document.querySelectorAll('.lv').forEach(x=>x.classList.toggle('on',x===b));lv=b.dataset.lv.split(',').map(Number)}
setLv(document.querySelector('.lv'));document.querySelectorAll('.lv').forEach(b=>b.onclick=()=>setLv(b));
$('#k').oninput=()=>$('#kv').textContent=(+$('#k').value).toFixed(1);
$('#kr').oninput=()=>$('#krv').textContent=(+$('#kr').value).toFixed(1);
function send(){const r=Math.PI/180;
 return fetch(`/cmd?vx=${dir[0]*lv[0]}&vy=${dir[1]*lv[0]}&w=${dir[2]*lv[1]*r}&k=${$('#k').value}&kr=${$('#kr').value}`).then(r=>r.json()).then(s=>{
  $('#status').textContent=s.estop?'비상 정지됨 (STOP_robot) - 프로그램을 다시 켜세요':`연결됨 · ${dir.some(v=>v)?'움직이는 중':'멈춤'} · 힘 ×${s.k.toFixed(1)} · 회전 힘 ×${s.kr.toFixed(1)} · 급정지 ${s.hard}회`;
  $('#hst').textContent='손: '+s.hand;$('#hfist').classList.toggle('on',s.hand==='주먹');$('#hidx').classList.toggle('on',s.hand.startsWith('검지'));
 }).catch(()=>$('#status').textContent='연결 끊김 (로봇은 0.5초 뒤 스스로 멈춤)')}
setInterval(send,100);
function press(d,el){dir=d;document.querySelectorAll('.pad button').forEach(x=>x.classList.toggle('on',x===el&&d.some(v=>v)))}
function release(){dir=[0,0,0];document.querySelectorAll('.pad button').forEach(x=>x.classList.remove('on'))}
document.querySelectorAll('.pad button').forEach(b=>{const d=b.dataset.d.split(',').map(Number);
 b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);press(d,b)};b.onpointerup=release;b.onpointercancel=release;});
function hard(){release();fetch('/hard')}
$('#hard').onclick=hard;
function handTo(p){fetch('/hand?pose='+p)}
$('#hfist').onclick=()=>handTo('fist');$('#hidx').onclick=()=>handTo('index');
const K={w:[1,0,0],s:[-1,0,0],a:[0,1,0],d:[0,-1,0],q:[0,0,1],e:[0,0,-1],arrowup:[1,0,0],arrowdown:[-1,0,0],arrowleft:[0,0,1],arrowright:[0,0,-1]};
let down=null;
addEventListener('keydown',e=>{if(e.target.tagName==='INPUT'||e.target.tagName==='SELECT')return;const k=e.key.toLowerCase();
 if(k===' '){e.preventDefault();hard();return}
 if(k==='f'){handTo('fist');return} if(k==='i'){handTo('index');return}
 if('123'.includes(k)&&k.length===1){setLv(document.querySelectorAll('.lv')[+k-1]);return}
 if(K[k]){e.preventDefault();if(down===k)return;down=k;press(K[k],document.querySelector(`[data-d="${K[k].join(',')}"]`))}});
addEventListener('keyup',e=>{if(e.key.toLowerCase()===down){down=null;release()}});
addEventListener('blur',release);
// 말하기: 미리 만든 SunHi mp3 (파이 /voice) -> 없으면 브라우저 목소리. 블루투스 스피커 깨워 두기
let ac=null,cur=null;
function keepAwake(){if(ac)return false;ac=new AudioContext();const n=ac.sampleRate*2,b=ac.createBuffer(1,n,ac.sampleRate),d=b.getChannelData(0);
 for(let i=0;i<n;i++)d[i]=(Math.random()*2-1)*0.0005;const s=ac.createBufferSource();s.buffer=b;s.loop=true;s.connect(ac.destination);s.start();
 $('#voice').textContent='스피커 깨워 두는 중 (안 들리는 소리)';return true}
function speak(t,btn){const first=keepAwake();if(cur){cur.pause();cur=null}speechSynthesis.cancel();
 document.querySelectorAll('.playing').forEach(x=>x.classList.remove('playing'));if(btn)btn.classList.add('playing');
 const go=()=>{const a=new Audio('/voice?t='+encodeURIComponent(t));cur=a;
  a.onended=()=>btn&&btn.classList.remove('playing');
  a.onerror=()=>{const u=new SpeechSynthesisUtterance(t);u.lang='ko-KR';const v=speechSynthesis.getVoices().filter(v=>v.lang.startsWith('ko'));
   if(v.length)u.voice=v[0];u.onend=()=>btn&&btn.classList.remove('playing');speechSynthesis.speak(u)};a.play().catch(a.onerror)};
 setTimeout(go,first?1000:0)}
function btn(t,parent){const b=document.createElement('button');b.textContent=t;b.onclick=()=>speak(b.dataset.t||t,b);parent.appendChild(b);return b}
function row(){const r=document.createElement('div');r.className='row';return r}
const names=ANI.map(a=>a[0]);
document.querySelectorAll('.o').forEach((s,i)=>{names.forEach(n=>{const o=document.createElement('option');o.textContent=n;s.appendChild(o)});s.selectedIndex=i;s.onchange=orderBtns});
function josa(w,a,b){const c=w.charCodeAt(w.length-1)-0xAC00;return (c>=0&&c<11172&&c%28)?a:b}
function orderBtns(){const o=[...document.querySelectorAll('.o')].map(s=>s.value).join(', ');const ob=$('#orderbtns');ob.innerHTML='';
 btn(`네, ${o} 순서대로 찾겠습니다`,ob);btn(`${o} 순서로 누르겠습니다`,ob)}
orderBtns();
let f1=row();FIXED.slice(0,2).forEach(t=>btn(t,f1));$('#fixed1').appendChild(f1);
ANI.forEach(([n,d])=>{const r=row();btn(`${n}${josa(n,'을','를')} 발견했습니다, 숫자는 ${d}입니다`,r);btn(`${n} 카드로 갑니다`,r);btn(`${n} 누릅니다`,r);$('#ani').appendChild(r)});
FIXED.slice(2).forEach((t,i)=>{if(i%2===0)f1=row(),$('#fixed2').appendChild(f1);btn(t,f1)});
$('#freeb').onclick=()=>speak($('#free').value);
</script></body></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, body, ctype="application/json", code=200):
        b = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype + ("; charset=utf-8" if ctype.startswith(("text", "application/json")) else ""))
        self.send_header("Content-Length", str(len(b)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(b)

    def _status(self):
        with lock:
            return json.dumps({"hard": st["hard"], "estop": st["estop"], "k": st["k"], "kr": st["kr"], "hand": st["hand"]}, ensure_ascii=False)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path == "/":
            return self._send(page(), "text/html")
        if u.path == "/voice":
            p = vpath(q.get("t", [""])[0])
            if os.path.exists(p):
                return self._send(open(p, "rb").read(), "audio/mpeg")
            return self._send(b"", "audio/mpeg", 404)
        if u.path == "/hand":
            threading.Thread(target=set_hand, args=(q.get("pose", ["fist"])[0],), daemon=True).start()
            return self._send(self._status())
        if u.path == "/cmd":
            try:
                vx, vy, w = (float(q.get(k, ["0"])[0]) for k in ("vx", "vy", "w"))
                kk = float(q.get("k", ["1"])[0])
                kr = float(q.get("kr", ["2"])[0])
            except ValueError:
                vx = vy = w = 0.0
                kk, kr = 1.0, 2.0
            if not all(math.isfinite(v) for v in (vx, vy, w)):
                vx = vy = w = 0.0
            wm = math.radians(MAX_W_DEG)
            with lock:
                st["cmd"] = (max(-MAX_V, min(MAX_V, vx)), max(-MAX_V, min(MAX_V, vy)), max(-wm, min(wm, w)))
                st["t"] = time.time()
                st["k"] = max(1.0, min(K_MAX, kk)) if math.isfinite(kk) else 1.0
                st["kr"] = max(1.0, min(KR_MAX, kr)) if math.isfinite(kr) else 2.0
        elif u.path == "/hard":
            with lock:
                st["cmd"], st["t"] = (0.0, 0.0, 0.0), 0.0
                car.stop()
                st["hard"] += 1
        else:
            return self.send_error(404)
        self._send(self._status())


def main():
    global hand
    if "--no-hand" not in sys.argv:
        try:
            from hand import open_hand
            hand = open_hand(CFG["hand"])
            print("손:", set_hand("fist"), flush=True)
        except BaseException as e:                 # 손이 안 켜져 있어도 운전은 됨
            print(f"손 연결 실패 ({e}) -> 손 없이", flush=True)
            hand = None
    n = len([f for f in os.listdir(VDIR)]) if os.path.isdir(VDIR) else 0
    print(f"말하기 소리 파일 {n}개 ({VDIR})", flush=True)
    threading.Thread(target=loop, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), H)
    print(f"수동 촬영 조종: http://<파이주소>:{PORT}   끝: Ctrl+C", flush=True)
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
        if hand is not None:
            try:
                hand.close()
            except Exception:
                pass
        print("멈춤. 끝")


if __name__ == "__main__":
    main()
