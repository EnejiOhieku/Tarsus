#!/usr/bin/env python3
"""Grid router, step 2 of 3 (system Python with numpy + scipy): A* over
F.Cu / B.Cu / In2.Cu with distance-transform clearance. Reads WORKDIR/jobs.json
and owner_*.bin from gridroute_raster.py, writes WORKDIR/routes.json.
"""
import heapq
import json
import math
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt

WD = sys.argv[1]
J = json.load(open(WD + "/jobs.json"))
W, H, RES = J["W"], J["H"], J["RES"]
LAY = J["layers"]  # F.Cu, B.Cu, In2.Cu
NL = len(LAY)
CLR = 0.15 + float(sys.argv[2] if len(sys.argv) > 2 else 0.08)  # netclass clearance + grid margin (DRC checks the result)
VIA_R = 0.3
LAYER_COST = {"F.Cu": 1.0, "B.Cu": 1.0, "In2.Cu": 1.6}
VIA_COST = 14.0
owner = np.stack([np.fromfile("%s/owner_%s.bin" % (WD, L.replace(".", "_")), dtype="<i4").reshape(H, W) for L in LAY])

NB = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
      (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]


def masks(code, hw):
    """free[l] = centreline allowed; via[y,x] = via allowed"""
    free = np.zeros((NL, H, W), bool)
    via = np.ones((H, W), bool)
    for l in range(NL):
        foreign = (owner[l] != 0) & (owner[l] != code)
        dist = distance_transform_edt(~foreign) * RES
        free[l] = dist >= CLR + hw
        via &= dist >= CLR + VIA_R
    return free, via


def paint_path(code, hw, cells):
    r = int(math.ceil(hw / RES))
    for (l, x, y) in cells:
        y0, y1, x0, x1 = max(0, y - r), min(H, y + r + 1), max(0, x - r), min(W, x + r + 1)
        sub = owner[l, y0:y1, x0:x1]
        sub[(sub == 0)] = code


def paint_via(code, x, y):
    r = int(math.ceil(VIA_R / RES))
    for l in range(NL):
        y0, y1, x0, x1 = max(0, y - r), min(H, y + r + 1), max(0, x - r), min(W, x + r + 1)
        sub = owner[l, y0:y1, x0:x1]
        sub[(sub == 0)] = code


def astar(starts, goal_test, h, free, via, max_exp=int(float(__import__("os").environ.get("GR_MAXEXP", "2.5e6")))):
    openq = []
    g = {}
    prev = {}
    for s in starts:
        g[s] = 0.0
        heapq.heappush(openq, (h(s), 0.0, s))
    exp = 0
    while openq:
        f, gc, s = heapq.heappop(openq)
        if gc > g.get(s, 1e18):
            continue
        if goal_test(s):
            path = [s]
            while path[-1] in prev:
                path.append(prev[path[-1]])
            return path[::-1]
        exp += 1
        if exp > max_exp:
            return None
        l, x, y = s
        lc = LAYER_COST[LAY[l]]
        for dx, dy, c in NB:
            nx, ny = x + dx, y + dy
            if 0 <= nx < W and 0 <= ny < H and free[l, ny, nx]:
                n = (l, nx, ny)
                ng = gc + c * lc
                if ng < g.get(n, 1e18):
                    g[n] = ng; prev[n] = s
                    heapq.heappush(openq, (ng + h(n), ng, n))
        if via[y, x]:
            for nl in range(NL):
                if nl != l and free[nl, y, x]:
                    n = (nl, x, y)
                    ng = gc + VIA_COST
                    if ng < g.get(n, 1e18):
                        g[n] = ng; prev[n] = s
                        heapq.heappush(openq, (ng + h(n), ng, n))
    return None


li = {L: i for i, L in enumerate(LAY)}
routes = []
fails = []
# short connections first
jobs = J["jobs"]


def span(j):
    if j["kind"] == "via":
        return 0
    ax = np.mean([c[1] for c in j["A"]]); ay = np.mean([c[2] for c in j["A"]])
    bx = np.mean([c[1] for c in j["B"]]); by = np.mean([c[2] for c in j["B"]])
    return math.hypot(ax - bx, ay - by)


FIRST = [a[8:] for a in sys.argv[3:] if a.startswith("--first=")]  # refs whose pins route first
jobs.sort(key=lambda j: (not any("of %s " % r in j["desc"] for r in FIRST), span(j)))
for j in jobs:
    code = j["code"]
    widths = [j["width"]] + ([0.5, 0.3] if j["width"] > 0.5 else ([0.2] if j["width"] > 0.2 else []))
    done = False
    for w in widths:
        hw = w / 2
        free, via = masks(code, hw)
        A = [(li[c[0]], c[1], c[2]) for c in j["A"]]
        starts = [s for s in A if free[s[0], s[2], s[1]]]
        if not starts:  # pad smaller than the clearance halo: allow its own cells
            starts = A
            for s in A:
                free[s[0], s[2], s[1]] = True
        if j["kind"] == "via":
            goal = lambda s: via[s[2], s[1]] and s[0] == 0
            hfun = lambda s: 0.0
        else:
            B = set((li[c[0]], c[1], c[2]) for c in j["B"])
            for s in B:
                free[s[0], s[2], s[1]] = True
            bx = np.array([c[1] for c in B]); by = np.array([c[2] for c in B])
            cx, cy = float(bx.mean()), float(by.mean())
            rad = float(np.hypot(bx - cx, by - cy).max())
            goal = lambda s: s in B
            hfun = lambda s: max(0.0, math.hypot(s[1] - cx, s[2] - cy) - rad)
        path = astar(starts, goal, hfun, free, via)
        if path:
            vias = [(path[i + 1][1], path[i + 1][2]) for i in range(len(path) - 1) if path[i][0] != path[i + 1][0]]
            if j["kind"] == "via":
                vias.append((path[-1][1], path[-1][2]))
            paint_path(code, hw, path)
            for (x, y) in vias:
                paint_via(code, x, y)
            routes.append(dict(net=j["net"], width=w, path=path, vias=vias))
            print("OK   %-14s w=%.2f len=%d vias=%d" % (j["net"], w, len(path), len(vias)), flush=True)
            done = True
            break
    if not done:
        fails.append(j["desc"])
        print("FAIL %-14s %s" % (j["net"], j["desc"]), flush=True)
json.dump(dict(routes=routes, fails=fails, X0=J["X0"], Y0=J["Y0"], RES=RES, layers=LAY), open(WD + "/routes.json", "w"))
print("routed %d, failed %d" % (len(routes), len(fails)))
