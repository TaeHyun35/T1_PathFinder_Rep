"""12/03 밤: 아는 미로로 다니기 ("미로 외우기").

벽을 훑으며 찾는 대신, 미로 지도(maze_real.json)를 미리 넣어 두고
  1) 손(앞으로 31 cm 뻗음)이 벽에 안 닿는 자리/방향만 골라 길을 계산 (Planner)
  2) 그 길을 따라감 (Follower). 좁은 길에서는 돌지 않고 앞/뒤(/옆)로, 도는 건 돌 수 있는 자리에서만
  3) 내 위치는 라이다 점을 미로 지도에 맞춰 계속 바로잡음 (ICP, heading.icp_xy)
  4) 카드 찾기는 "어디서 보면 벽면이 다 보이나" 를 미리 계산한 둘러보기 자리(tour)를 차례로 들름
설정값(속도, 벽과 띄울 거리 등)은 learn_known.py 가 시뮬 수백 판으로 고른 값(known_params.json)을 씀.

좌표: 미로 좌표 (m). x = 오른쪽, y = 위(그림 위쪽), 방향 0도 = 오른쪽(+x), 왼쪽으로 돌면 +.
"""
import heapq
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RES = 0.05                     # 길 계산 칸 (5 cm)
TOUR_CACHE = {}
NK = 8                         # 방향 8개 (45도씩)

GEOM = {"tip": 0.31, "base": 0.09, "half_w": 0.045, "body_r": 0.13, "cam_x": 0.23, "fov": 48.0}

DEFAULT_P = {
    "v": 0.16,            # 앞으로 가는 최고 속도 m/s
    "v_lat": 0.08,        # 옆으로 가는 최고 속도
    "w": 1.0,             # 회전 최고 속도 rad/s
    "w_min": 0.785,       # 제자리 회전 최소 (45도/초, 느리면 바퀴 헛돎)
    "m_hand": 0.04,       # 길 계산: 손과 벽 사이 최소 여유 m
    "m_body": 0.03,       # 길 계산: 몸통과 벽 사이 최소 여유
    "strafe": True,       # 옆으로 가기 허용 (뒷바퀴 헛돌면 False)
    "strafe_k": 2.5,      # 옆으로 가기 비용 배율 (클수록 덜 씀)
    "back_k": 1.5,        # 뒤로 가기 비용 배율
    "rot_pen": 0.4,       # 한 번 돌 때 더하는 비용 (초)
    "tol_xy": 0.03,
    "tol_th": 5.0,        # 도
    "look": 0.20,         # 앞 내다보기 거리 m
    "kp_xy": 1.6,
    "kp_th": 2.5,
    "k_steer": 3.0,       # 옆으로 못 갈 때 옆 오차를 방향으로 고치는 세기
    "look_s": 1.6,        # 둘러보기 자리에서 멈춰 보는 시간
    "push_gap": 0.04,     # 누르기 직전 손끝~벽 m
    "pre_max": 0.55,      # 카드 보기 자리: 몸 중심~벽 최대
    "door_gap": 0.10,     # 문 앞: 손끝~문
    "cam_min": 0.20,      # 카드 볼 때 카메라~카드 최소/최대
    "cam_max": 1.30,
    "inc_max": 55.0,
}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_params(path=None):
    p = dict(DEFAULT_P)
    path = path or os.path.join(HERE, "known_params.json")
    if os.path.exists(path):
        p.update(json.load(open(path, encoding="utf-8")).get("params", {}))
    return p


def load_maze(path=None):
    d = json.load(open(path or os.path.join(HERE, "maze_real.json"), encoding="utf-8"))
    d["walls"] = [((w[0], w[1]), (w[2], w[3])) for w in d["walls"]]
    d["door"] = ((d["door"][0], d["door"][1]), (d["door"][2], d["door"][3]))
    return d


def seg_dist(P, S):
    """점들 P (N,2) 와 선분들 S (M,4) 사이 거리 (N,M)"""
    A, B = S[:, :2], S[:, 2:]
    E = B - A
    L2 = (E ** 2).sum(1)
    L2[L2 == 0] = 1e-12
    t = np.clip(((P[:, None, :] - A[None]) * E[None]).sum(2) / L2[None], 0, 1)
    Q = A[None] + t[..., None] * E[None]
    return np.sqrt(((P[:, None, :] - Q) ** 2).sum(2))


def map_points(maze, step=0.03, door=True):
    pts = []
    for (a, b) in maze["walls"] + ([maze["door"]] if door else []):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]
    return np.array(pts)


class Planner:
    def __init__(self, maze, p, door_closed=True):
        self.m, self.p = maze, p
        segs = maze["walls"] + ([maze["door"]] if door_closed else [])
        self.S = np.array([[a[0], a[1], b[0], b[1]] for a, b in segs], float)
        self.nx, self.ny = int(round(maze["W"] / RES)) + 1, int(round(maze["H"] / RES)) + 1
        gx, gy = np.meshgrid(np.arange(self.nx) * RES, np.arange(self.ny) * RES, indexing="ij")
        self.P = np.stack([gx.ravel(), gy.ravel()], 1)
        self.ths = [k * math.pi / 4 for k in range(NK)]
        self.cl = np.stack([self._clear(self.P, t).reshape(self.nx, self.ny) for t in self.ths], -1)   # [i, j, k]
        # 돌기 k -> k+1 (45도) 동안 가장 나쁜 여유
        self.rc = np.stack([np.min(np.stack([self._clear(self.P, self.ths[k] + j * (math.pi / 4) / 6).reshape(self.nx, self.ny)
                                             for j in range(7)]), 0) for k in range(NK)], -1)

    def _clear(self, P, th, raw=False):
        g, p = GEOM, self.p
        mh, mb = (0.0, 0.0) if raw else (p["m_hand"], p["m_body"])
        c, s = math.cos(th), math.sin(th)
        out = seg_dist(P, self.S).min(1) - g["body_r"] - mb
        for d, hw in ((g["base"], g["half_w"]), ((g["base"] + g["tip"]) / 2, g["half_w"]), (g["tip"] - 0.02, g["half_w"]), (g["tip"], 0.0)):
            Q = P + np.array([c * d, s * d])
            out = np.minimum(out, seg_dist(Q, self.S).min(1) - hw - mh)
        return out

    def clear(self, x, y, th, raw=False):
        """이 자세에서 벽까지 여유 (m). 0 보다 작으면 여유 부족 (raw=True 면 실제로 닿음)"""
        return float(self._clear(np.array([[x, y]]), th, raw)[0])

    def sweep_clear(self, x, y, th0, th1, raw=False):
        n = max(2, int(abs(wrap(th1 - th0)) / math.radians(7)) + 1)
        return min(self.clear(x, y, th0 + wrap(th1 - th0) * k / (n - 1), raw) for k in range(n))

    def node(self, x, y, th):
        i = min(self.nx - 1, max(0, int(round(x / RES))))
        j = min(self.ny - 1, max(0, int(round(y / RES))))
        return i, j, int(round(wrap(th) / (math.pi / 4))) % NK

    def plan(self, start, goal, relax=1.0):
        """start, goal = (x, y, th). 돌려줌: 자세 목록 [(x, y, th)] 또는 None"""
        p = self.p
        si, gi = self.node(*start), self.node(*goal)
        cs, cg = self.cl[si], self.cl[gi]
        lim = -(1 - relax) * p["m_hand"]                  # relax < 1 이면 여유를 줄여서라도 길 찾기

        def near(n, m_, r=5):
            return abs(n[0] - m_[0]) <= r and abs(n[1] - m_[1]) <= r

        def ok(n, c):
            return c >= lim or (c >= cs - 1e-9 and near(n, si)) or (c >= cg - 1e-9 and near(n, gi))

        moves = []
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di or dj:
                    moves.append((di, dj))
        v = p["v"]
        h = lambda n: math.hypot(n[0] - gi[0], n[1] - gi[1]) * RES / v
        openl = [(h(si), 0.0, si)]
        came, best = {si: None}, {si: 0.0}
        found = False
        while openl:
            f, g_, n = heapq.heappop(openl)
            if n == gi:
                found = True
                break
            if g_ > best.get(n, 1e9) + 1e-9:
                continue
            i, j, k = n
            th = self.ths[k]
            nbrs = []
            for di, dj in moves:
                i2, j2 = i + di, j + dj
                if not (0 <= i2 < self.nx and 0 <= j2 < self.ny):
                    continue
                n2 = (i2, j2, k)
                if not ok(n2, self.cl[n2]):
                    continue
                L = RES * math.hypot(di, dj)
                ang = math.atan2(dj, di) - th
                ca, sa = math.cos(ang), abs(math.sin(ang))
                if sa > 0.05 and not p["strafe"]:
                    continue
                cost = L * ((abs(ca) * (p["back_k"] if ca < -0.05 else 1.0)) + sa * p["strafe_k"]) / v
                nbrs.append((n2, cost))
            for dk in (1, -1):
                k2 = (k + dk) % NK
                r = self.rc[i, j, k] if dk == 1 else self.rc[i, j, k2]
                if ok((i, j, k2), r):
                    nbrs.append(((i, j, k2), (math.pi / 4) / p["w"] + p["rot_pen"]))
            for n2, cost in nbrs:
                g2 = g_ + cost
                if g2 < best.get(n2, 1e9) - 1e-9:
                    best[n2], came[n2] = g2, n
                    heapq.heappush(openl, (g2 + h(n2), g2, n2))
        if not found:
            return None
        path, n = [], gi
        while n is not None:
            path.append((n[0] * RES, n[1] * RES, self.ths[n[2]]))
            n = came[n]
        path.reverse()
        path[0] = (start[0], start[1], path[0][2])     # 실제 시작 자리에서 (방향은 칸 방향으로 먼저 돌림)
        path.append((goal[0], goal[1], goal[2]))
        return path


def to_items(path):
    """자세 목록 -> [("turn", (x, y), th) / ("move", [(x, y)...], th)]"""
    items, run = [], None
    cur_th = None
    for x, y, th in path:
        if cur_th is None or abs(wrap(th - cur_th)) > 1e-3:
            if run and len(run[1]) > 1:
                items.append(run)
            items.append(("turn", (x, y), th))
            run, cur_th = ("move", [(x, y)], th), th
        else:
            L = math.hypot(x - run[1][-1][0], y - run[1][-1][1])
            if L > 1e-6:                                   # 12/04: 긴 한 칸(카드 다가가기 등)은 5 cm 마다 점을 채움 (가운데서 "길 벗어남" 으로 멈추던 문제)
                px, py = run[1][-1]
                n = max(1, int(math.ceil(L / 0.05)))
                for k in range(1, n + 1):
                    run[1].append((px + (x - px) * k / n, py + (y - py) * k / n))
    if run and len(run[1]) > 1:
        items.append(run)
    return items


class Follower:
    """길 따라가기. step(자세, 시각) -> (vx, vy, w, 상태)  상태: go / done / off(길에서 벗어남) / stuck"""

    def __init__(self, path, p):
        self.items, self.p, self.i, self.t0, self.j = to_items(path), p, 0, None, 0
        self.first, self.prog = True, None

    def step(self, pose, now):
        p = self.p
        x, y, th = pose
        if self.i >= len(self.items):
            return 0.0, 0.0, 0.0, "done"
        it = self.items[self.i]
        if self.t0 is None:
            self.t0, self.j = now, 0
        el = now - self.t0
        c, s = math.cos(th), math.sin(th)
        if it[0] == "turn":
            e = wrap(it[2] - th)
            if abs(e) < math.radians(p["tol_th"]) or (self.first and abs(e) < math.radians(23) and False):
                return self._next(pose, now)
            if el > 3 + abs(e) / p["w_min"] * 3:
                return 0.0, 0.0, 0.0, "stuck"
            w = math.copysign(min(p["w"], max(p["w_min"], p["kp_th"] * abs(e))), e)
            ex, ey = it[1][0] - x, it[1][1] - y               # 제자리 지키기
            vx, vy = self._hold(c * ex + s * ey, -s * ex + c * ey, 0.05)
            return vx, vy, w, "go"
        pts = it[1]
        # 가장 가까운 점 (앞으로만)
        dmin, jb = 9.0, self.j
        for j in range(self.j, min(len(pts), self.j + 12)):
            d = math.hypot(pts[j][0] - x, pts[j][1] - y)
            if d < dmin:
                dmin, jb = d, j
        self.j = jb
        if dmin > 0.10:
            return 0.0, 0.0, 0.0, "off"
        ex_, ey_ = pts[-1][0] - x, pts[-1][1] - y
        d_end = math.hypot(ex_, ey_)
        # 끝을 지나쳤나 (진행 방향으로 투영)
        if len(pts) >= 2:
            ux, uy = pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]
            past = (ux * ex_ + uy * ey_) < 0
        else:
            past = False
        if d_end < p["tol_xy"] or (past and d_end < 0.06):
            return self._next(pose, now)
        L = sum(math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]) for k in range(len(pts) - 1))
        if el > 4 + 3 * L / p["v"]:
            return 0.0, 0.0, 0.0, "stuck"
        # 12/04: 앞 점을 바로 겨누면 모서리를 안쪽으로 질러 벽 끝에 걸림 -> 길 방향(접선)으로 가면서 길에서 벗어난 만큼만 되돌림
        j2 = min(len(pts) - 1, jb + 2)
        j1 = j2 - 2 if j2 >= 2 else 0
        if j2 == j1:
            j1, j2 = max(0, len(pts) - 2), len(pts) - 1
        tx, ty = pts[j2][0] - pts[j1][0], pts[j2][1] - pts[j1][1]
        tn = math.hypot(tx, ty) or 1e-9
        tx, ty = tx / tn, ty / tn
        # 길(가까운 점을 지나는 접선)까지 옆 오차
        qx, qy = pts[jb][0] - x, pts[jb][1] - y
        along = qx * tx + qy * ty
        cx_, cy_ = qx - along * tx, qy - along * ty
        last = self.i == len(self.items) - 1 or self.items[self.i + 1][0] == "turn"
        spd = min(p["v"], max(0.04, p["kp_xy"] * d_end)) if last else p["v"]
        if d_end < 0.08:                                  # 끝 바로 앞: 끝점으로 곧장
            tx, ty = ex_ / (d_end or 1e-9), ey_ / (d_end or 1e-9)
            cx_ = cy_ = 0.0
        kc = p.get("k_track", 2.5)
        corr = min(0.08, kc * math.hypot(cx_, cy_))
        cn = math.hypot(cx_, cy_) or 1e-9
        wx, wy = tx * spd + cx_ / cn * corr, ty * spd + cy_ / cn * corr
        # 진척 없음 (3초 동안 끝까지 거리가 2 cm 도 안 줄면) -> 걸림
        if self.prog is None or d_end < self.prog[0] - 0.02:
            self.prog = (d_end, now)
        elif now - self.prog[1] > 3.0:
            return 0.0, 0.0, 0.0, "stuck"
        vx, vy = c * wx + s * wy, -s * wx + c * wy
        e = wrap(it[2] - th)
        w = max(-p["w"], min(p["w"], p["kp_th"] * e))
        if p["strafe"]:
            vy = max(-p["v_lat"], min(p["v_lat"], vy))
        else:
            w += max(-0.6, min(0.6, p["k_steer"] * vy * (1 if vx >= 0 else -1)))
            vy = 0.0
        return vx, vy, w, "go"

    def _hold(self, ex, ey, vmax):
        k = self.p["kp_xy"]
        vx = max(-vmax, min(vmax, k * ex))
        vy = max(-vmax, min(vmax, k * ey)) if self.p["strafe"] else 0.0
        if math.hypot(ex, ey) < 0.015:
            return 0.0, 0.0
        return vx, vy

    def _next(self, pose, now):
        self.i += 1
        self.t0, self.first, self.prog = None, False, None
        if self.i >= len(self.items):
            return 0.0, 0.0, 0.0, "done"
        return self.step(pose, now)


def well_posed(ref, src, r, inl=0.05):
    """12/04: 지도 맞추기 결과를 믿어도 되나. 벽 한 면만 보이면 (점이 한 줄) 옆/방향이 안 정해짐 -> 안 믿음.
    맞은 점들이 두 방향 이상으로 퍼져 있어야 함 (작은 쪽 퍼짐 표준편차 6 cm 이상)."""
    c, s = math.cos(r[2]), math.sin(r[2])
    q = src @ np.array([[c, s], [-s, c]]) + (r[0], r[1])
    d2 = ((q[:, None, :] - ref[None, :, :]) ** 2).sum(-1).min(1)
    good = q[d2 < inl * inl]
    if len(good) < 30:
        return False
    ev = np.linalg.eigvalsh(np.cov((good - good.mean(0)).T))
    return float(ev[0]) > 0.06 ** 2


class SimLoc:
    """시뮬용 '내 위치': 명령으로 어림잡고 (바퀴 오차 모름) 라이다를 미로 지도에 맞춰 바로잡음 (실제와 같은 방식)"""

    def __init__(self, maze, start):
        from heading import icp_xy, to_xy
        self.icp, self.to_xy = icp_xy, to_xy
        self.ref = map_points(maze, 0.03, door=True)
        self.pose = tuple(start)
        self.t, self.t_icp = None, -9.0
        self.fixes = 0

    def step(self, scan, cmd, now):
        if self.t is not None:
            dt = now - self.t
            x, y, th = self.pose
            c, s = math.cos(th), math.sin(th)
            self.pose = (x + (cmd[0] * c - cmd[1] * s) * dt, y + (cmd[0] * s + cmd[1] * c) * dt, th + cmd[2] * dt)
        self.t = now
        if scan is not None and now - self.t_icp > 0.3:
            self.t_icp = now
            src = self.to_xy(scan)
            if len(src) > 120:
                src = src[np.linspace(0, len(src) - 1, 120).astype(int)]
            r = self.icp(self.ref, src, self.pose, iters=12)
            if r[3] > 0.5 and math.hypot(r[0] - self.pose[0], r[1] - self.pose[1]) < 0.15 and abs(wrap(r[2] - self.pose[2])) < 0.12                     and well_posed(self.ref, src, r):
                self.pose = (r[0], r[1], r[2])
                self.fixes += 1
        return self.pose


# ---------------------------------------------------------------- 카드 자리 / 둘러보기
def faces(maze, step=0.05):
    """카드가 붙을 수 있는 벽면 점들 [(x, y, nx, ny)] (미로 안쪽 면만, 문 제외)"""
    W, H = maze["W"], maze["H"]
    out = []
    for (a, b) in maze["walls"]:
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        for sgn in (1, -1):
            nx, ny = -uy * sgn, ux * sgn
            for k in range(int((L - 0.06) / step) + 1):
                t = 0.03 + k * step
                x, y = a[0] + ux * t + nx * 0.005, a[1] + uy * t + ny * 0.005
                if 0.02 < x < W - 0.02 and 0.02 < y < H - 0.02:
                    out.append((x, y, nx, ny))
    return out


def visible(maze, S, cam, th, pts, p):
    """카메라 자리 cam, 방향 th 에서 벽면 점들이 (카드로) 보이나 -> bool 배열"""
    P = np.array([q[:2] for q in pts])
    N = np.array([q[2:] for q in pts])
    V = P - np.array(cam)
    d = np.hypot(V[:, 0], V[:, 1])
    bear = np.arctan2(V[:, 1], V[:, 0]) - th
    bear = np.arctan2(np.sin(bear), np.cos(bear))
    half = math.radians(GEOM["fov"] / 2 - 6)
    inc = np.degrees(np.arccos(np.clip((-(V * N).sum(1)) / np.maximum(d, 1e-9), -1, 1)))
    ok = (d > p["cam_min"]) & (d < p["cam_max"]) & (np.abs(bear) < half) & (inc < p["inc_max"])
    # 가려짐: 카메라 -> 점 선분이 다른 벽을 지나면 안 보임
    idx = np.where(ok)[0]
    if len(idx):
        A = np.array(cam)
        for (a, b) in [((s[0], s[1]), (s[2], s[3])) for s in S]:
            for ii in idx:
                if not ok[ii]:
                    continue
                if _cross(A, P[ii] - N[ii] * 0.0 + (A - P[ii]) * 0.03, a, b):
                    ok[ii] = False
    return ok


def _cross(p1, p2, a, b):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2 = orient(p1, p2, a), orient(p1, p2, b)
    o3, o4 = orient(a, b, p1), orient(a, b, p2)
    return (o1 * o2 < 0) and (o3 * o4 < 0)


def make_tour(maze, p, planner=None, start=None):
    """벽면 전부를 볼 수 있는 둘러보기 자리들을 고르고 (욕심쟁이 덮기), 길 비용으로 순서를 정함"""
    pl = planner or Planner(maze, p)
    start = start or tuple(maze["start"][:2]) + (math.radians(maze["start"][2]),)
    pts = faces(maze)
    cands = []
    for i in range(0, pl.nx, 2):
        for j in range(0, pl.ny, 2):
            for k in range(NK):
                if pl.cl[i, j, k] >= 0.02:
                    x, y, th = i * RES, j * RES, pl.ths[k]
                    cam = (x + math.cos(th) * GEOM["cam_x"], y + math.sin(th) * GEOM["cam_x"])
                    cands.append(((x, y, th), visible(maze, pl.S, cam, th, pts, p)))
    left = np.ones(len(pts), bool)
    chosen = []
    while left.any():
        best = max(cands, key=lambda c: (c[1] & left).sum())
        gain = int((best[1] & left).sum())
        if gain < 2:
            break
        chosen.append(best[0])
        left &= ~best[1]
    # 순서: 가까운 것부터 (실제 길 비용), 2-opt 로 다듬기
    def cost(a, b):
        path = pl.plan(a, b)
        if path is None:
            return 99.0
        return path_time(path, p)
    order, cur, rest = [], start, list(chosen)
    while rest:
        nxt = min(rest, key=lambda q: cost(cur, q))
        order.append(nxt)
        rest.remove(nxt)
        cur = nxt
    return {"poses": [[round(q[0], 3), round(q[1], 3), round(math.degrees(q[2]), 1)] for q in order],
            "uncovered": int(left.sum()), "faces": len(pts)}


def path_time(path, p):
    t = 0.0
    for a, b in zip(path, path[1:]):
        t += math.hypot(b[0] - a[0], b[1] - a[1]) / p["v"] + abs(wrap(b[2] - a[2])) / p["w"]
    return t


def card_poses(maze, planner, q, p):
    """카드(벽 위 점 q=(x,y,nx,ny)) 를 누르러 갈 자세: (보기 자리, 누르기 자리). 손끝이 벽에서 push_gap"""
    x, y, nx, ny = q
    th = math.atan2(-ny, -nx)
    best_pre, best_push = None, None
    lats = [0.0]
    for k in range(1, 8):                                              # 모서리 가까우면 옆으로 (판 폭 19 cm 안: 최대 7 cm)
        lats += [0.01 * k, -0.01 * k]
    first = None
    dpush = GEOM["tip"] + p["push_gap"]
    for lat in lats:
        bx, by = x + (-ny) * lat, y + nx * lat
        dpush = GEOM["tip"] + p["push_gap"]
        push = (bx + nx * dpush, by + ny * dpush, th)
        if planner.clear(*push, raw=True) < 0.0:
            continue
        pre = None
        d = p["pre_max"]
        while d > dpush + 0.03:
            cand = (bx + nx * d, by + ny * d, th)
            if planner.clear(*cand) >= 0:
                pre = cand
                break
            d -= 0.02
        if pre is None:                       # 12/04: 여유 있는 보기 자리가 없으면 (모서리) 옆으로 더 옮겨 봄
            first = first or (push, push)
            continue
        best_pre, best_push = pre, push
        break
    if best_pre is None and first:
        best_pre, best_push = first
    if best_pre is not None and best_pre is not best_push:
        # 12/04: 구석 카드 - 보기 자리는 벽 여유 때문에 옆으로 비켜도, 누르는 자리는 판 가운데에 더 가깝게 (벽까지 실제 1.5 cm 이상이면)
        lat_pre = -(best_pre[0] - x) * ny + (best_pre[1] - y) * nx
        if abs(lat_pre) > 0.005:
            sg = 1 if lat_pre > 0 else -1
            for k in range(0, int(round(abs(lat_pre) * 100))):
                lat = sg * 0.01 * k
                bx, by = x + (-ny) * lat, y + nx * lat
                push = (bx + nx * dpush, by + ny * dpush, th)
                if planner.clear(*push, raw=True) >= 0.015:
                    best_push = push
                    break
    return best_pre, best_push


def snap_card(maze, x, y, fx=None, fy=None):
    """카드 위치 어림값 -> 가장 가까운 벽면 점 (x, y, nx, ny). (fx, fy) = 본 자리 (어느 쪽 면인지)"""
    best = None
    for (a, b) in maze["walls"]:
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        t = max(0.0, min(L, (x - a[0]) * ux + (y - a[1]) * uy))
        px, py = a[0] + ux * t, a[1] + uy * t
        d = math.hypot(x - px, y - py)
        nx, ny = -uy, ux
        sx, sy = (fx, fy) if fx is not None else (x, y)
        if (sx - px) * nx + (sy - py) * ny < 0:
            nx, ny = -nx, -ny
        if best is None or d < best[0]:
            best = (d, px, py, nx, ny)
    return best[1:]


def ray_wall(maze, ox, oy, ang, door=True):
    """(ox, oy) 에서 ang 방향으로 처음 닿는 벽 점과 거리"""
    best = None
    dx, dy = math.cos(ang), math.sin(ang)
    for (a, b) in maze["walls"] + ([maze["door"]] if door else []):
        ex, ey = b[0] - a[0], b[1] - a[1]
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((a[0] - ox) * ey - (a[1] - oy) * ex) / den
        u = ((a[0] - ox) * dy - (a[1] - oy) * dx) / den
        if t > 1e-6 and 0 <= u <= 1 and (best is None or t < best):
            best = t
    if best is None:
        return None
    return ox + dx * best, oy + dy * best, best


def door_pose(maze, p):
    (a, b) = maze["door"]
    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    ex, ey = b[0] - a[0], b[1] - a[1]
    L = math.hypot(ex, ey)
    nx, ny = -ey / L, ex / L
    W, H = maze["W"], maze["H"]
    if not (0 < mx + nx * 0.1 < W and 0 < my + ny * 0.1 < H):
        nx, ny = -nx, -ny                       # 미로 안쪽으로
    d = GEOM["tip"] + p["door_gap"]
    return (mx + nx * d, my + ny * d, math.atan2(-ny, -nx))


if __name__ == "__main__":
    import sys
    import time
    mz, p = load_maze(), load_params()
    t0 = time.time()
    pl = Planner(mz, p)
    print(f"길 계산 준비 {time.time() - t0:.1f}초, 칸 {pl.nx}x{pl.ny}x{NK}")
    st = tuple(mz["start"][:2]) + (math.radians(mz["start"][2]),)
    dp = door_pose(mz, p)
    t0 = time.time()
    path = pl.plan(st, dp)
    print(f"출발 -> 문: {'못 찾음' if path is None else f'{len(path)}점, 약 {path_time(path, p):.0f}초'} (계산 {time.time() - t0:.2f}초)")
    if "tour" in sys.argv:
        t0 = time.time()
        tour = make_tour(mz, p, pl, st)
        print(f"둘러보기 자리 {len(tour['poses'])}개, 못 보는 벽면 점 {tour['uncovered']}/{tour['faces']} ({time.time() - t0:.0f}초)")
        print(tour["poses"])
