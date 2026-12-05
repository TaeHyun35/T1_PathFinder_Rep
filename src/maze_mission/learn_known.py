"""12/03 밤: 시뮬로 '아는 미로 다니기' 설정 학습 (여러 판 돌려 보고 좋은 설정 고르기).

한 설정마다 여러 판(카드 자리, 바퀴 오차, 옆으로 가기 오차가 매번 다름)을 돌려 점수를 매긴다.
  12/03 밤 (팀: "손이 안 걸리는 게 제일 중요, 속도는 상관없음") ->
  점수 = 손이 벽에 닿음(누르기 빼고) 0.1초당 300 + 몸이 벽에 닿음 0.1초당 100
        + 손~벽 최소 여유가 4 cm 보다 작으면 cm 당 150 + 실패 600 + 걸린 시간 x 0.1 (시간은 거의 안 봄)
1라운드: 기본값 + 무작위 설정들. 다음 라운드: 잘한 설정들 근처를 더 찾음 (교차 엔트로피 방식).
마지막에 처음 보는 판들로 다시 확인하고 known_params.json 에 저장.

  .venv\\Scripts\\python maze_mission\\learn_known.py --rounds 3 --pop 24 --seeds 6
  .venv\\Scripts\\python maze_mission\\learn_known.py --no-strafe     옆으로 가기 없이 (뒷바퀴 헛돌 때)
"""
import argparse
import contextlib
import io
import json
import math
import os
import random
import sys
import time
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SPACE = {                      # 이름: (최소, 최대)
    "v": (0.08, 0.22),
    "v_lat": (0.04, 0.12),
    "w": (0.8, 1.6),
    "m_hand": (0.03, 0.09),
    "m_body": (0.01, 0.05),
    "strafe_k": (1.2, 5.0),
    "rot_pen": (0.0, 1.5),
    "look_s": (0.8, 2.2),
    "kp_xy": (0.8, 3.0),
    "kp_th": (1.5, 4.0),
    "look": (0.10, 0.30),
    "tol_xy": (0.015, 0.05),
    "k_steer": (1.0, 5.0),
}


def run_one(job):
    params, seed, stage = job
    import mission
    from common import load_config
    cfg = load_config(None)
    cfg["known_nocache"] = True
    a = argparse.Namespace(sim=True, known=True, kparams="", kp_over=params, seed=seed, stage=stage, order="", vwalls="",
                           virtual_press=False, maze="real", true_pose=False, station=False)
    cfg["sim_maze"] = "real"
    buf = io.StringIO()
    t0 = time.time()
    try:
        with contextlib.redirect_stdout(buf):
            res, t, bumps, hh, hmin = mission.cmd_run(cfg, a)
        world, m = mission.cmd_run.last
    except Exception as e:
        import traceback
        tb = traceback.format_exc().strip().splitlines()
        return {"seed": seed, "stage": stage, "res": "ERR " + str(e)[:80] + " @ " + " | ".join(l.strip() for l in tb[-4:-1])[:300], "t": 900, "hand": 0, "body": 0, "hmin": 0, "wall": time.time() - t0}
    near = ("PUSH", "CLOSE", "SHOW_CODE", "WAIT_DOOR", "BREAKOUT")
    hand = sum(v for k, v in world.hand_tag.items() if k not in near)
    body = sum(v for k, v in world.bump_tag.items() if k not in near) - hand
    trans = [l for l in buf.getvalue().splitlines() if " -> " in l and "]" in l]
    st_t = {}
    for (t1, s1), (t2, _) in zip(m._st_hist, m._st_hist[1:] + [(m.t(), "")]) if hasattr(m, "_st_hist") else []:
        st_t[s1] = round(st_t.get(s1, 0) + t2 - t1, 1)
    return {"seed": seed, "stage": stage, "res": res, "t": t, "hand": hand * 0.02, "body": max(0, body) * 0.02,
            "hmin": world.hand_min, "fixes": getattr(getattr(m, "sloc", None), "fixes", 0), "wall": time.time() - t0,
            "last": trans[-1][:160] if trans else "", "pushed": getattr(world, "card_pushed", []), "order": m.order, "st_t": st_t}


def score(r):
    s = 0.1 * r["t"] + (0 if r["res"] == "DONE" else 600)
    s += 3000 * r["hand"] + 1000 * r["body"]
    s += 150 * max(0.0, 4.0 - r["hmin"] * 100)
    return s


def sample(rng, mean=None, sd=None):
    p = {}
    for k, (lo, hi) in SPACE.items():
        if mean is None:
            v = rng.uniform(lo, hi)
        else:
            v = rng.gauss(mean[k], sd[k])
        p[k] = round(min(hi, max(lo, v)), 3)
    return p


def evaluate(pool, plist, seeds, strafe):
    jobs = []
    for i, p in enumerate(plist):
        pp = dict(p, strafe=strafe)
        for s in seeds:
            jobs.append((pp, s, "keys" if s % 2 == 0 else "gesture"))
    out = pool.map(run_one, jobs, chunksize=1)
    res = []
    for i, p in enumerate(plist):
        rs = out[i * len(seeds):(i + 1) * len(seeds)]
        res.append((sum(score(r) for r in rs) / len(rs), p, rs))
    return sorted(res, key=lambda x: x[0])


def summary(rs):
    ok = sum(r["res"] == "DONE" for r in rs)
    clean = sum(r["hand"] == 0 for r in rs)
    tt = [r["t"] for r in rs if r["res"] == "DONE"]
    return (f"성공 {ok}/{len(rs)}, 손 안 닿음 {clean}/{len(rs)}, 평균 {sum(tt) / max(1, len(tt)):.0f}초, "
            f"손~벽 최소 {min(r['hmin'] for r in rs) * 100:.1f}cm")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--pop", type=int, default=24)
    ap.add_argument("--seeds", type=int, default=6)
    ap.add_argument("--test-seeds", type=int, default=20)
    ap.add_argument("--procs", type=int, default=max(1, (os.cpu_count() or 4) - 2))
    ap.add_argument("--no-strafe", action="store_true")
    ap.add_argument("--out", default=os.path.join(HERE, "known_params.json"))
    a = ap.parse_args()
    rng = random.Random(7)
    import known
    base = {k: known.DEFAULT_P[k] for k in SPACE}
    strafe = not a.no_strafe
    hist = []
    t0 = time.time()
    with Pool(a.procs) as pool:
        seeds = list(range(100, 100 + a.seeds))
        plist = [base] + [sample(rng) for _ in range(a.pop - 1)]
        best_all = []
        for rd in range(a.rounds):
            res = evaluate(pool, plist, seeds, strafe)
            best_all = sorted(best_all + res, key=lambda x: x[0])[:6]
            b = best_all[0]
            print(f"[{rd + 1}라운드] {time.time() - t0:.0f}초  최고 점수 {b[0]:.0f}  ({summary(b[2])})", flush=True)
            hist.append({"round": rd + 1, "best": b[0], "summary": summary(b[2]),
                         "base": next((r[0] for r in res if r[1] == base), None)})
            elite = [r[1] for r in best_all[:5]]
            mean = {k: sum(e[k] for e in elite) / len(elite) for k in SPACE}
            sd = {k: max((SPACE[k][1] - SPACE[k][0]) * 0.06,
                         math.sqrt(sum((e[k] - mean[k]) ** 2 for e in elite) / len(elite))) for k in SPACE}
            plist = elite[:2] + [sample(rng, mean, sd) for _ in range(a.pop - 2)]
            seeds = list(range(100 + (rd + 1) * 50, 100 + (rd + 1) * 50 + a.seeds))     # 라운드마다 새 판 (외워 버리기 방지)
        # 처음 보는 판으로 확인: 기본값 vs 학습값 (상위 3개 중 가장 좋은 것)
        test = list(range(5000, 5000 + a.test_seeds))
        cands = [base]
        for r in best_all:
            if r[1] not in cands and len(cands) < 4:
                cands.append(r[1])
        fin = evaluate(pool, cands, test, strafe)
    for sc, p, rs in fin:
        tag = "기본값" if p == base else "학습값"
        print(f"  확인 {tag}: 점수 {sc:.0f}  {summary(rs)}")
    best = fin[0]
    base_r = next(r for r in fin if r[1] == base)
    json.dump({"params": dict(best[1], strafe=strafe), "score": round(best[0], 1), "summary": summary(best[2]),
               "base_score": round(base_r[0], 1), "base_summary": summary(base_r[2]), "history": hist,
               "made": time.strftime("%Y-%m-%d %H:%M"), "test_seeds": a.test_seeds,
               "runs": [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()} for r in best[2]]},
              open(a.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("저장:", a.out, f"({time.time() - t0:.0f}초)")


if __name__ == "__main__":
    main()
