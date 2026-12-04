"""로봇 목소리 (12/04): Edge 한국어 SunHi, 밝고 빠르게 (목소리 고르기 3번).

- 대사 mp3 를 models/voice_sunhi_bright/ 에 미리 만들어 둠 -> 시연 때 인터넷 없어도 됨.
  미리 만들기: 4_make_voice.bat  (= python pc/voice.py)
- 목록에 없는 대사: 인터넷 되면 그때 만들어 저장, 안 되면 윈도우 Heami 로.
- 블루투스 스피커는 깨는 동안(0.5~1초) 앞소리가 잘림 -> 앞에 0.8초 쉼을 붙여 틂.
"""
import asyncio
import hashlib
import io
import itertools
import os
import subprocess
import sys
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
VOICE = "ko-KR-SunHiNeural"
OPT = {"rate": "+15%", "pitch": "+15Hz"}
VDIR = os.path.join(HERE, "models", "voice_sunhi_bright")
LEAD_S = 0.8
RATE = 24000


def path_for(text):
    return os.path.join(VDIR, hashlib.sha1(text.strip().encode("utf-8")).hexdigest()[:16] + ".mp3")


async def _mp3(text):
    import edge_tts
    buf = bytearray()
    async for ch in edge_tts.Communicate(text, VOICE, **OPT).stream():
        if ch["type"] == "audio":
            buf += ch["data"]
    return bytes(buf)


def make(text, timeout=8.0):
    """mp3 를 만들어 저장하고 경로를 돌려줌 (인터넷 필요). 실패하면 예외."""
    p = path_for(text)
    if not os.path.exists(p):
        data = asyncio.run(asyncio.wait_for(_mp3(text), timeout))
        if len(data) < 1000:
            raise RuntimeError("빈 소리")
        os.makedirs(VDIR, exist_ok=True)
        with open(p + ".tmp", "wb") as f:
            f.write(data)
        os.replace(p + ".tmp", p)
    return p


def _wav_bytes(mp3_path):
    import av
    import numpy as np
    chunks = []
    with av.open(mp3_path) as c:
        rs = av.AudioResampler(format="s16", layout="mono", rate=RATE)
        for fr in c.decode(audio=0):
            for r in rs.resample(fr):
                chunks.append(r.to_ndarray().reshape(-1))
        for r in rs.resample(None):
            chunks.append(r.to_ndarray().reshape(-1))
    pcm = np.concatenate([np.zeros(int(LEAD_S * RATE), np.int16)] + chunks).astype(np.int16)
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(pcm.tobytes())
    return out.getvalue()


def _heami(text):
    safe = text.replace("'", "''")
    ps = ("Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
          "try { $s.SelectVoice('Microsoft Heami Desktop') } catch {}; $s.Rate = 0; "
          "$p = New-Object System.Speech.Synthesis.PromptBuilder([Globalization.CultureInfo]'ko-KR'); "
          f"$p.AppendBreak([TimeSpan]::FromMilliseconds({int(LEAD_S * 1000)})); "
          f"$p.AppendText('{safe}'); $s.Speak($p); $s.Dispose()")
    subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True)


def say(text):
    """말하기 (끝날 때까지 기다림). 돌려주는 값: 'sunhi' / 'sunhi-new' / 'heami'"""
    import winsound
    p, how = path_for(text), "sunhi"
    if not os.path.exists(p):
        try:
            make(text)
            how = "sunhi-new"
        except Exception:
            p = None
    if p:
        try:
            winsound.PlaySound(_wav_bytes(p), winsound.SND_MEMORY)
            return how
        except Exception:
            pass
    _heami(text)
    return "heami"


# ---- 미션 대사 목록 (pi/mission.py 의 speak() 와 글자까지 같아야 미리 만든 파일을 씀) ----
ANIMALS = ["강아지", "판다", "거북이", "토끼", "기린", "코끼리"]      # pi/common.py animals 의 ko


def josa(word, a="을", b="를"):
    c = ord(word[-1]) - 0xAC00
    return a if 0 <= c < 11172 and c % 28 else b


FIXED = [
    "비밀번호 입력 위치를 발견했습니다", "단서를 전부 확인했습니다, 비밀번호를 입력하겠습니다",
    "동물 카드와 탈출 위치를 모두 기억했습니다, 출발점으로 돌아갑니다", "카드를 모두 찾았습니다, 출발점으로 돌아갑니다",
    "지도를 완성했습니다, 다음 단계를 진행합니다", "정답입니다, 탈출합니다", "다시 보여 드리겠습니다",
    "비밀번호 확인에 실패했습니다", "정답입니다, 문이 열리면 탈출합니다", "누른 순서가 틀렸다고 합니다",
    "확인 결과가 오지 않습니다", "탈출했습니다", "3단계를 마쳤습니다", "키가 안 눌렸습니다, 다시 누르겠습니다",
    "말씀하신 동물 앞에 모두 다녀왔습니다", "비밀번호를 입력하러 가겠습니다", "문이 열렸습니다, 탈출 성공입니다",
    "틀렸다고 합니다", "입력을 마쳤습니다", "틀렸으니 재시도하겠습니다", "눌렀습니다", "누르기를 끝냈습니다",
    "정답입니다, 탈출구로 이동합니다", "문이 열립니다",
    "탈출구에 도착했습니다, 비밀번호를 손가락으로 보여 드리겠습니다", "탈출구에 도착했습니다, 문이 열리기를 기다립니다",
    "탈출구에 도착했습니다, 나가겠습니다", "비밀번호 입력 위치에 도착했습니다", "키보드 앞에 섰습니다",
    "미로를 다 둘러봤습니다, 출발점으로 돌아갑니다", "탈출구로 갑니다",
    "손가락 비밀번호 탈출 시연을 시작합니다", "동물 키 탈출 시연을 시작합니다", "1단계 보정을 시작합니다",
    "3단계, 동물 카드와 탈출 위치를 찾겠습니다", "5단계, 탈출구로 가겠습니다", "2번 마커 앞에 서기 시험을 시작합니다",
]


def mission_lines():
    out = list(FIXED)
    for k in ANIMALS:
        for d in "0123456789":
            out += [f"{k}{josa(k)} 발견했습니다, 숫자는 {d}입니다", f"{k} 카드 확인, 숫자는 {d}입니다"]
        out += [f"{k} 앞에 도착했습니다", f"{k} 누릅니다", f"{k}{josa(k, '은', '는')} 위치를 모릅니다, 건너뜁니다",
                f"{k} 카드로 갑니다", f"{k} 앞에 서기 시험을 시작합니다", f"{k}{josa(k)} 못 찾았습니다, 한 번 더 둘러봅니다"]
    for o in itertools.permutations(ANIMALS, 3):
        s = ", ".join(o)
        out += [f"네, {s} 순서대로 찾겠습니다", f"{s} 순서로 누르겠습니다", f"{s} 순서로 찾아가겠습니다"]
    for c in itertools.product("1234", repeat=3):
        out.append("비밀번호는 " + ", ".join(c) + "입니다")
    # 12/04: 4마리 순서 (기린1 거북이3 판다2 토끼4 배치) + 4자리 비밀번호
    for o in itertools.permutations(["기린", "거북이", "판다", "토끼"], 4):
        s = ", ".join(o)
        out += [f"네, {s} 순서대로 찾겠습니다", f"{s} 순서로 누르겠습니다", f"{s} 순서로 찾아가겠습니다"]
    for c in itertools.permutations("1234", 4):
        out.append("비밀번호는 " + ", ".join(c) + "입니다")
    return list(dict.fromkeys(out))


async def _make_all(lines, n=8):
    sem, done, fail = asyncio.Semaphore(n), [0], []

    async def one(t):
        p = path_for(t)
        if os.path.exists(p):
            done[0] += 1
            return
        async with sem:
            for _ in range(3):
                try:
                    data = await asyncio.wait_for(_mp3(t), 20)
                    if len(data) > 1000:
                        with open(p + ".tmp", "wb") as f:
                            f.write(data)
                        os.replace(p + ".tmp", p)
                        break
                except Exception:
                    await asyncio.sleep(1)
            else:
                fail.append(t)
        done[0] += 1
        if done[0] % 50 == 0:
            print(f"  {done[0]}/{len(lines)}", flush=True)

    os.makedirs(VDIR, exist_ok=True)
    await asyncio.gather(*(one(t) for t in lines))
    return fail


if __name__ == "__main__":
    if len(sys.argv) > 1:                      # python voice.py "말할 문장"  -> 바로 말해 보기
        print(say(" ".join(sys.argv[1:])))
        sys.exit()
    lines = mission_lines()
    print(f"미션 대사 {len(lines)}개를 SunHi(밝게) 목소리로 만듭니다 -> {VDIR}")
    fail = asyncio.run(_make_all(lines))
    print(f"끝. 실패 {len(fail)}개" + (": " + " / ".join(fail[:5]) if fail else ""))
