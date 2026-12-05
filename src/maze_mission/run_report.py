"""12/03: 처음부터 끝까지 돌린 기록(jsonl)으로 성능 지표 표 만들기. 시뮬 기록과 실제 기록이 같은 형식 -> 같은 표로 비교.

  python run_report.py logs\\station_20261204_*.jsonl            실제 (파이에서 가져온 기록)
  python run_report.py logs\\sim_seed*_20261204_*.jsonl --name 시뮬
  python run_report.py --sim 20 --stage keys                     시뮬 20판 돌리고 바로 표

지표 (시험 전에 정해 둠, 바꾸지 않음):
  전체 성공      = 문으로 나감 (BREAKOUT -> DONE). 키 방식은 누른 순서도 맞아야 함
  단계 성공      = 둘러보기(찾을 카드 다 찾음) / 출발점 복귀 / 카드마다 누르기(목표 키 = 눌린 키) / 문 앞 도착 / 문 결과 / 나가기
  손 안전        = 다닐 때(누르기, 문 앞 제외) 지도 기준 손~벽 최소 여유, 2 cm 미만이던 시간
                   (실제는 '어림 위치'로 계산 -> 사람이 본 '손 닿음' 칸을 같이 적어서 비교)
  시간           = 전체, 단계별
  성공률은 윌슨 95% 구간으로 (예: 19/20 -> 95%, 76~99%). 100% 라고 쓰지 않음.
결과: logs/report_<이름>_<시각>.md (표) + .csv (한 판 한 줄, 사람이 적을 칸 포함)
"""
import argparse
import csv
import glob
import json
import math
import os
import time

HERE = os.path.dirname(os.path.abspath(__file__))
NEAR = ("PUSH", "CLOSE", "CENTER", "SHOW_CODE", "WAIT_DOOR", "BREAKOUT", "DONE", "FAIL")
STAGES = [("TOUR", "둘러보기"), ("EXPLORE", "탐색(벽 훑기)"), ("HOME", "출발점 복귀"), ("GOTO_CARD", "카드로 가기"),
          ("GOTO_KP", "문 앞 가기"), ("SHOW_CODE", "손가락 보여 주기"), ("WAIT_DOOR", "문 결과 기다림"), ("BREAKOUT", "나가기")]


def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 0.0, 0.0
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, max(0.0, c - h), min(1.0, c + h)


def pct(k, n):
    p, lo, hi = wilson(k, n)
    return f"{k}/{n} ({p * 100:.0f}%, 95% 구간 {lo * 100:.0f}~{hi * 100:.0f}%)" if n else "-"


def one(path):
    recs = [json.loads(l) for l in open(path, encoding="utf-8") if l.strip()]
    ev = [r for r in recs if "ev" in r]
    ticks = [r for r in recs if "st" in r]
    end = next((r for r in reversed(ev) if r["ev"] == "end"), {})
    trans = [r for r in ev if r["ev"] == "state"]
    pushes = [r for r in ev if r["ev"] == "push"]
    order = end.get("order", [])
    out = {"file": os.path.basename(path), "stage": end.get("stage", ""), "sim": end.get("sim"), "known": end.get("known"),
           "res": end.get("res", "?"), "t": round(ticks[-1]["t"], 1) if ticks else 0}
    out["escaped"] = any(r["frm"] == "BREAKOUT" and r["to"] == "DONE" for r in trans)
    # 단계
    out["tour_ok"] = any(r["frm"] in ("TOUR", "EXPLORE") and r["to"] == "HOME" for r in trans)
    out["home_ok"] = any(r["frm"] == "HOME" and "도착" in r.get("why", "") and "실패" not in r.get("why", "") for r in trans)
    out["kp_ok"] = any(r["frm"] in ("GOTO_KP", "CARD_GO", "APPROACH") and r["to"] in ("SHOW_CODE", "WAIT_DOOR", "BREAKOUT") for r in trans)
    door = [r for r in trans if r["frm"] in ("SHOW_CODE", "WAIT_DOOR")]
    out["door_ok"] = any(r["to"] == "BREAKOUT" for r in door)
    out["push_n"] = len(pushes)
    out["push_ok"] = sum(1 for p in pushes if p.get("key") == p.get("target"))
    seq = [p.get("key") for p in pushes]
    out["keys_ok"] = (seq == order) if out["stage"] == "keys" else None
    out["success"] = out["escaped"] and (out["keys_ok"] is not False)
    # 손 안전 (다닐 때)
    mov = [r for r in ticks if r.get("st") not in NEAR]
    cls = [r["cl"] for r in mov if "cl" in r]
    tcl = [r["true_cl"] for r in mov if "true_cl" in r]
    use = tcl if tcl else cls
    out["clear_min_cm"] = round(min(use) * 100, 1) if use else None
    out["clear_src"] = "시뮬 정답" if tcl else ("지도+어림 위치" if cls else "-")
    dt = 0.1
    out["under2cm_s"] = round(sum(dt for c in use if c < 0.02), 1) if use else None
    out["touch_s"] = round(sum(dt for c in use if c <= 0.0), 1) if use else None
    # 단계별 시간
    st_t = {}
    for a, b in zip(ticks, ticks[1:]):
        st_t[a["st"]] = st_t.get(a["st"], 0) + (b["t"] - a["t"])
    for k, _ in STAGES:
        out["t_" + k] = round(st_t.get(k, 0.0), 1)
    out["fixes"] = end.get("fixes")
    out["fail_at"] = "" if out["success"] else (trans[-1]["frm"] + ": " + trans[-1].get("why", "") if trans else "?")
    return out


def report(rows, name):
    n = len(rows)
    L = [f"# 성능 지표: {name} ({time.strftime('%Y-%m-%d %H:%M')})", "", f"판 수 {n}", "",
         "| 지표 | 결과 |", "|---|---|"]
    L.append(f"| 전체 성공 (문으로 나감{' + 키 순서' if any(r['stage'] == 'keys' for r in rows) else ''}) | {pct(sum(r['success'] for r in rows), n)} |")
    L.append(f"| 둘러보기: 찾을 카드 다 찾음 | {pct(sum(r['tour_ok'] for r in rows), n)} |")
    L.append(f"| 출발점 복귀 | {pct(sum(r['home_ok'] for r in rows), n)} |")
    pn, pk = sum(r["push_n"] for r in rows), sum(r["push_ok"] for r in rows)
    if pn:
        L.append(f"| 카드 누르기: 목표 키가 눌림 (누른 횟수 기준) | {pct(pk, pn)} |")
    L.append(f"| 문 앞 도착 | {pct(sum(r['kp_ok'] for r in rows), n)} |")
    L.append(f"| 문 결과 맞음 | {pct(sum(r['door_ok'] for r in rows), n)} |")
    cl = [r for r in rows if r["clear_min_cm"] is not None]
    if cl:
        L.append(f"| 다닐 때 손이 벽에 안 닿은 판 | {pct(sum(r['touch_s'] == 0 for r in cl), len(cl))} ({cl[0]['clear_src']}) |")
        L.append(f"| 다닐 때 손~벽 최소 여유 (판마다 최소의 중간값 / 가장 나쁜 판) | {sorted(r['clear_min_cm'] for r in cl)[len(cl) // 2]} cm / {min(r['clear_min_cm'] for r in cl)} cm |")
        L.append(f"| 2 cm 보다 가까웠던 시간 (판 평균) | {sum(r['under2cm_s'] for r in cl) / len(cl):.1f} 초 |")
    ok = [r for r in rows if r["success"]]
    if ok:
        ts = sorted(r["t"] for r in ok)
        L.append(f"| 걸린 시간 (성공한 판, 중간값 / 최대) | {ts[len(ts) // 2]:.0f} 초 / {ts[-1]:.0f} 초 |")
    L += ["", "단계별 평균 시간 (초): " + ", ".join(f"{ko} {sum(r['t_' + k] for r in rows) / n:.0f}" for k, ko in STAGES if any(r['t_' + k] for r in rows))]
    fails = [r for r in rows if not r["success"]]
    if fails:
        L += ["", "실패한 판:"] + [f"- {r['file']}: {r['fail_at']}" for r in fails]
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*")
    ap.add_argument("--name", default="")
    ap.add_argument("--sim", type=int, default=0, help="시뮬로 이만큼 돌리고 표 (아는 미로)")
    ap.add_argument("--stage", default="keys")
    ap.add_argument("--start", type=int, default=9000)
    ap.add_argument("--out", default=os.path.join(HERE, "logs"), help="표 저장 폴더")
    a = ap.parse_args()
    files = []
    for f in a.files:
        files += glob.glob(f)
    if a.sim:
        import subprocess
        import sys
        for s in range(a.start, a.start + a.sim):
            out = subprocess.run([sys.executable, os.path.join(HERE, "mission.py"), "run", "--sim", "--known", "--stage", a.stage, "--seed", str(s)],
                                 capture_output=True, text=True, encoding="utf-8", errors="replace", env=dict(os.environ, PYTHONIOENCODING="utf-8"))
            for line in out.stdout.splitlines():
                if "그림 " in line and line.startswith("결과"):
                    files.append(line.split("그림 ")[-1].strip().replace(".png", ".jsonl"))
            print(f"시뮬 {s - a.start + 1}/{a.sim}", flush=True)
        a.name = a.name or f"시뮬 {a.stage} {a.sim}판"
    rows = []
    for f in sorted(set(files)):
        try:
            r = one(f)
            if r["res"] != "?":                  # 끝 기록(ev=end)이 없는 파일(중간에 끊김/옛 형식)은 표에서 빼고 알림
                rows.append(r)
            else:
                print("건너뜀 (끝 기록 없음):", os.path.basename(f))
        except Exception as e:
            print("건너뜀:", os.path.basename(f), e)
    if not rows:
        print("기록 파일이 없음")
        return
    name = a.name or "실제"
    md = report(rows, name)
    print(md)
    os.makedirs(a.out, exist_ok=True)
    base = os.path.join(a.out, time.strftime(f"report_{name.replace(' ', '_')}_%Y%m%d_%H%M%S"))
    open(base + ".md", "w", encoding="utf-8").write(md)
    keys = list(rows[0].keys()) + ["손 닿음(눈으로 본 횟수)", "사람 개입 횟수", "실패 원인(사람)", "메모"]
    with open(base + ".csv", "w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    print("저장:", base + ".md", base + ".csv")


if __name__ == "__main__":
    main()
