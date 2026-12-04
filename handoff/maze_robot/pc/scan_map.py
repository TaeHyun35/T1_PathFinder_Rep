"""12/04: 실제 주행 라이다 기록(station_scans_*.jsonl)을 미로 지도(maze_real.json) 위에 겹쳐 그림.

  .venv\\Scripts\\python pc\\scan_map.py from_pi\\logs\\station_scans_tour_....jsonl
-> 같은 이름 .png (회색 = 미로 지도 벽, 색 점 = 라이다가 본 벽, 파란 선 = 로봇이 간 길)
라이다 점이 지도 벽 위에 겹치면 위치 맞추기(ICP)가 잘 된 것.
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
plt.rcParams["font.family"] = ["Malgun Gothic", "sans-serif"]
plt.rcParams["axes.unicode_minus"] = False


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def main(path, maze_path=None, every=3):
    maze = json.load(open(maze_path or os.path.join(HERE, "..", "pi", "maze_real.json"), encoding="utf-8"))
    s0 = maze["start"]
    S0 = (s0[0], s0[1], math.radians(s0[2]))
    rows = [json.loads(l) for l in open(path, encoding="utf-8") if l.strip()]
    rows = [r for r in rows if "odo" in r]
    fig, ax = plt.subplots(figsize=(9, 7))
    for w in maze["walls"]:
        x1, y1, x2, y2 = (w[0][0], w[0][1], w[1][0], w[1][1]) if isinstance(w[0], list) else w
        ax.plot([x1, x2], [y1, y2], color="#555", lw=4, alpha=0.5, zorder=1)
    xs, ys, cs = [], [], []
    path_xy = []
    for i, r in enumerate(rows):
        P = compose(S0, r["odo"])
        path_xy.append(P[:2])
        if i % every:
            continue
        c, s = math.cos(P[2]), math.sin(P[2])
        for a, d in zip(r["a"], r["d"]):
            if d <= 0.05 or d > 3.5:
                continue
            ar = math.radians(a)
            lx, ly = d * math.cos(ar), d * math.sin(ar)
            xs.append(P[0] + c * lx - s * ly)
            ys.append(P[1] + s * lx + c * ly)
            cs.append(r["t"])
    sc = ax.scatter(xs, ys, c=cs, s=2, cmap="viridis", zorder=2)
    fig.colorbar(sc, ax=ax, label="시간 (초)")
    px, py = zip(*path_xy)
    ax.plot(px, py, color="#1f6fd6", lw=2, zorder=3, label="로봇이 간 길")
    ax.scatter([px[0]], [py[0]], s=80, color="#1f6fd6", zorder=4, label="출발")
    ax.scatter([px[-1]], [py[-1]], s=80, marker="x", color="#c62828", zorder=4, label="끝")
    end_err = math.hypot(px[-1] - px[0], py[-1] - py[0])
    ax.set_title(f"라이다 지도 겹치기 · {rows[-1]['t']:.0f}초 · 끝-출발 거리 {end_err * 100:.0f} cm")
    ax.set_aspect("equal")
    ax.set_xlim(-0.3, 2.7)
    ax.set_ylim(-0.3, 2.1)
    ax.legend(loc="upper right", fontsize=8)
    out = os.path.splitext(path)[0] + ".png"
    fig.savefig(out, dpi=110, bbox_inches="tight")
    print(out)


if __name__ == "__main__":
    main(sys.argv[1])
