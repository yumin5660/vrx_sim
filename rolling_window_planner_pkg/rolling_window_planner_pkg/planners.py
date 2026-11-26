"""격자 위 경로 계획 (순수 함수, ROS 의존 없음).

좌표: 격자 '로컬' 연속 좌표 [m]. (0,0) = 셀 [0,0] 의 모서리, 축0 = North, 축1 = East.
비용: cost[i,j] ≥ 1 (빈 물 = 1, 장애물 근처 band 에서 증가), inf = 통과 불가.
경로 비용 = Σ 구간 길이 × 구간 평균 셀 비용  → 같은 지표로 A*/RRT*/이전 경로를 비교한다.
"""
import heapq
import math
import time

import numpy as np
from scipy.ndimage import label

SQRT2 = math.sqrt(2.0)


def pi2pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def loc_to_cell(p, res):
    return int(math.floor(p[0] / res)), int(math.floor(p[1] / res))


def cell_center(c, res):
    return np.array([(c[0] + 0.5) * res, (c[1] + 0.5) * res])


# ═════════════════════════════════════════════════════════════════════════
#  구간 비용 / 경로 비용
# ═════════════════════════════════════════════════════════════════════════

def segment_cells_cost(cost: np.ndarray, res: float, a, b) -> np.ndarray:
    """선분 a→b 를 res/2 간격으로 샘플링한 셀 비용 (격자 밖 = inf)."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    L = float(np.hypot(*(b - a)))
    k = max(2, int(math.ceil(L / (0.5 * res))) + 1)
    t = np.linspace(0.0, 1.0, k)[:, None]
    p = a + t * (b - a)
    ci = np.floor(p[:, 0] / res).astype(np.int64)
    cj = np.floor(p[:, 1] / res).astype(np.int64)
    n0, n1 = cost.shape
    ok = (ci >= 0) & (ci < n0) & (cj >= 0) & (cj < n1)
    out = np.full(k, np.inf)
    out[ok] = cost[ci[ok], cj[ok]]
    return out


def segment_cost(cost, res, a, b) -> float:
    c = segment_cells_cost(cost, res, a, b)
    if not np.all(np.isfinite(c)):
        return math.inf
    return float(np.hypot(*(np.asarray(b) - np.asarray(a)))) * float(c.mean())


def path_cost(path: np.ndarray, cost: np.ndarray, res: float) -> float:
    if path is None or len(path) < 2:
        return 0.0 if path is not None else math.inf
    total = 0.0
    for a, b in zip(path[:-1], path[1:]):
        s = segment_cost(cost, res, a, b)
        if not math.isfinite(s):
            return math.inf
        total += s
    return total


def path_length(path: np.ndarray) -> float:
    if path is None or len(path) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))


# ═════════════════════════════════════════════════════════════════════════
#  inflate 안에서 출발할 때 (탈출 비용)
# ═════════════════════════════════════════════════════════════════════════

def escape_adjusted_cost(cost: np.ndarray, dist: np.ndarray, start_cell,
                         inflate_r: float, penalty: float) -> np.ndarray:
    """출발 셀이 inflate 안(inf)이면, 출발 셀과 이어진 inf 덩어리만 유한 비용으로 바꾼다.

    비용 = penalty × (1 + 장애물에 가까운 정도) → 바깥쪽으로 빠져나가는 경로가 가장 싸다.
    다른 장애물 덩어리는 그대로 inf 라 관통하지 않는다.
    """
    i, j = start_cell
    if not (0 <= i < cost.shape[0] and 0 <= j < cost.shape[1]) or np.isfinite(cost[i, j]):
        return cost
    lab, _ = label(~np.isfinite(cost))
    blob = lab == lab[i, j]
    out = cost.copy()
    closeness = np.clip((inflate_r - dist[blob]) / max(inflate_r, 1e-6), 0.0, 1.0)
    out[blob] = penalty * (1.0 + closeness)
    return out


# ═════════════════════════════════════════════════════════════════════════
#  목표(출구) 선정
# ═════════════════════════════════════════════════════════════════════════

def select_goal(cost: np.ndarray, res: float, start, wp, *,
                exit_margin_cells: int, goal_search_r: float,
                exit_angle_weight_m: float, exit_keep_weight_m: float,
                prev_exit_bearing: float | None):
    """→ (goal_loc, is_exit, exit_bearing) 또는 None.

    WP 가 window 안(가장자리 margin 제외)이면 WP. WP 셀이 inflate 안이면 WP 에서
    goal_search_r 안의 가장 가까운 통과 가능 셀.
    WP 가 밖이면 가장자리 링의 통과 가능 셀 중
        |c−s| + |wp−c| + w_ang·|방위차(c, wp)| + w_keep·|방위차(c, 이전 출구)|
    가 최소인 셀 (뒤 항이 출구 히스테리시스).
    """
    n0, n1 = cost.shape
    m = max(1, int(exit_margin_cells))
    start = np.asarray(start, dtype=float)
    wp = np.asarray(wp, dtype=float)
    wc = loc_to_cell(wp, res)
    finite = np.isfinite(cost)

    if m <= wc[0] < n0 - m and m <= wc[1] < n1 - m:
        if finite[wc]:
            return wp, False, None
        ii, jj = np.nonzero(finite)
        if len(ii) == 0:
            return None
        cen = np.column_stack([(ii + 0.5) * res, (jj + 0.5) * res])
        d = np.linalg.norm(cen - wp, axis=1)
        k = int(np.argmin(d))
        if d[k] > goal_search_r:
            return None
        return cen[k], False, None

    # 가장자리 링
    idx = np.arange(m, n0 - m)
    ring = np.concatenate([
        np.column_stack([np.full_like(idx, m), idx]),
        np.column_stack([np.full_like(idx, n0 - 1 - m), idx]),
        np.column_stack([idx, np.full_like(idx, m)]),
        np.column_stack([idx, np.full_like(idx, n1 - 1 - m)]),
    ])
    ring = ring[finite[ring[:, 0], ring[:, 1]]]
    if len(ring) == 0:
        return None
    cen = (ring + 0.5) * res
    v = cen - start
    bearing = np.arctan2(v[:, 1], v[:, 0])
    wp_b = math.atan2(wp[1] - start[1], wp[0] - start[0])
    ang = np.abs((bearing - wp_b + np.pi) % (2 * np.pi) - np.pi)
    score = (np.linalg.norm(v, axis=1) + np.linalg.norm(wp - cen, axis=1)
             + exit_angle_weight_m * ang)
    if prev_exit_bearing is not None and exit_keep_weight_m > 0.0:
        score += exit_keep_weight_m * np.abs((bearing - prev_exit_bearing + np.pi) % (2 * np.pi) - np.pi)
    k = int(np.argmin(score))
    return cen[k], True, float(bearing[k])


# ═════════════════════════════════════════════════════════════════════════
#  A*
# ═════════════════════════════════════════════════════════════════════════

_MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


def astar(cost: np.ndarray, res: float, start, goal, max_expand: int = 200000):
    """8-연결 격자 A*. 간선 비용 = 이동 길이(셀) × 두 셀 평균 비용. 휴리스틱 = 유클리드(셀).

    비용 ≥ 1 이라 휴리스틱이 admissible → 최적. 같은 맵이면 같은 경로(결정적).
    대각 이동은 양옆 직교 셀이 둘 다 통과 가능할 때만 (모서리 관통 금지).
    → 로컬 [m] 경로 (K,2) 또는 None
    """
    n0, n1 = cost.shape
    s = loc_to_cell(start, res)
    g = loc_to_cell(goal, res)
    if not (0 <= s[0] < n0 and 0 <= s[1] < n1 and 0 <= g[0] < n0 and 0 <= g[1] < n1):
        return None
    flat = cost.ravel().tolist()
    INF = math.inf
    su, gu = s[0] * n1 + s[1], g[0] * n1 + g[1]
    if flat[su] == INF or flat[gu] == INF:
        return None
    gi, gj = g
    gcost = {su: 0.0}
    parent = {su: -1}
    closed = bytearray(n0 * n1)
    heap = [(math.hypot(s[0] - gi, s[1] - gj), 0.0, su)]
    found = False
    expanded = 0
    while heap:
        _, gc, u = heapq.heappop(heap)
        if closed[u]:
            continue
        closed[u] = 1
        if u == gu:
            found = True
            break
        expanded += 1
        if expanded > max_expand:
            break
        ui, uj = divmod(u, n1)
        cu = flat[u]
        for di, dj, step in _MOVES:
            vi, vj = ui + di, uj + dj
            if vi < 0 or vi >= n0 or vj < 0 or vj >= n1:
                continue
            v = vi * n1 + vj
            if closed[v]:
                continue
            cv = flat[v]
            if cv == INF:
                continue
            if di and dj and (flat[ui * n1 + vj] == INF or flat[vi * n1 + uj] == INF):
                continue
            ng = gc + step * 0.5 * (cu + cv)
            if ng < gcost.get(v, INF):
                gcost[v] = ng
                parent[v] = u
                heapq.heappush(heap, (ng + math.hypot(vi - gi, vj - gj), ng, v))
    if not found:
        return None
    cells = []
    u = gu
    while u != -1:
        cells.append(divmod(u, n1))
        u = parent[u]
    cells.reverse()
    path = (np.array(cells, dtype=float) + 0.5) * res
    path[0] = np.asarray(start, dtype=float)
    path[-1] = np.asarray(goal, dtype=float)
    return path


# ═════════════════════════════════════════════════════════════════════════
#  RRT*
# ═════════════════════════════════════════════════════════════════════════

def rrt_star(cost: np.ndarray, res: float, start, goal, *,
             max_iter: int = 2000, step_m: float = 1.5, radius_m: float = 3.0,
             goal_bias: float = 0.15, goal_tol_m: float = 0.75,
             time_budget_s: float = 0.25, rng: np.random.Generator | None = None):
    """연속 공간 RRT* (격자 비용으로 충돌·비용 평가). → 로컬 [m] 경로 또는 None.

    max_iter 또는 time_budget_s 중 먼저 닿는 쪽에서 멈춘다. 목표 영역(goal_tol_m) 안
    노드 중 비용 최소를 고르고, 목표점까지 직선이 통과 가능하면 목표점을 붙인다.
    """
    rng = rng or np.random.default_rng()
    start = np.asarray(start, dtype=float)
    goal = np.asarray(goal, dtype=float)
    hi = np.array(cost.shape, dtype=float) * res
    N = max_iter + 1
    nodes = np.empty((N, 2))
    parent = np.full(N, -1, dtype=np.int64)
    g = np.full(N, np.inf)
    nodes[0], g[0] = start, 0.0
    k = 1
    t0 = time.monotonic()

    # 직선으로 바로 닿으면 끝 (RRT 무작위성 없이 결정적)
    direct = segment_cost(cost, res, start, goal)
    if math.isfinite(direct):
        return np.vstack([start, goal])

    for _ in range(max_iter):
        if time.monotonic() - t0 > time_budget_s:
            break
        x = goal if rng.random() < goal_bias else rng.random(2) * hi
        d2 = np.sum((nodes[:k] - x) ** 2, axis=1)
        near_i = int(np.argmin(d2))
        dvec = x - nodes[near_i]
        dl = math.sqrt(d2[near_i])
        if dl < 1e-9:
            continue
        new = nodes[near_i] + dvec * min(1.0, step_m / dl)
        ci, cj = loc_to_cell(new, res)
        if not (0 <= ci < cost.shape[0] and 0 <= cj < cost.shape[1]) or not np.isfinite(cost[ci, cj]):
            continue
        # 부모 선택
        dn = np.sqrt(np.sum((nodes[:k] - new) ** 2, axis=1))
        near = np.flatnonzero(dn <= radius_m)
        if near_i not in near:
            near = np.append(near, near_i)
        best_p, best_g = -1, math.inf
        edge = {}
        for q in near[np.argsort(g[near] + dn[near])]:
            if g[q] + dn[q] >= best_g:      # 비용 ≥ 길이 이므로 더 볼 필요 없음
                break
            e = segment_cost(cost, res, nodes[q], new)
            edge[int(q)] = e
            if g[q] + e < best_g:
                best_p, best_g = int(q), g[q] + e
        if best_p < 0:
            continue
        nodes[k], parent[k], g[k] = new, best_p, best_g
        # rewire
        for q in near:
            q = int(q)
            if q == best_p:
                continue
            if best_g + dn[q] >= g[q]:
                continue
            e = edge.get(q)
            if e is None:
                e = segment_cost(cost, res, nodes[q], new)
            if best_g + e < g[q]:
                parent[q], g[q] = k, best_g + e
        k += 1

    dg = np.linalg.norm(nodes[:k] - goal, axis=1)
    cand = np.flatnonzero(dg <= goal_tol_m)
    if len(cand) == 0:
        return None
    best, best_total, append_goal = -1, math.inf, False
    for q in cand:
        e = segment_cost(cost, res, nodes[q], goal)
        tot, app = (g[q] + e, True) if math.isfinite(e) else (g[q], False)
        if tot < best_total:
            best, best_total, append_goal = int(q), tot, app
    pts = []
    q = best
    while q != -1:
        pts.append(nodes[q])
        q = int(parent[q])
    pts.reverse()
    if append_goal:
        pts.append(goal)
    return np.array(pts)


# ═════════════════════════════════════════════════════════════════════════
#  후처리
# ═════════════════════════════════════════════════════════════════════════

def shortcut_prune(path: np.ndarray, cost: np.ndarray, res: float) -> np.ndarray:
    """앞에서부터 가장 멀리 직선으로 이을 수 있는 점으로 건너뛴다.

    직선 구간의 최대 셀 비용이 원래 부분경로의 최대 셀 비용을 넘지 않을 때만 잇는다
    → 계획 때 확보한 장애물 여유를 깎지 않는다.
    """
    if path is None or len(path) <= 2:
        return path
    seg_max = [float(np.max(segment_cells_cost(cost, res, a, b))) for a, b in zip(path[:-1], path[1:])]
    out = [path[0]]
    i = 0
    n = len(path)
    while i < n - 1:
        j_best = i + 1
        sub_max = seg_max[i]
        for j in range(i + 2, n):
            sub_max = max(sub_max, seg_max[j - 1])
            c = segment_cells_cost(cost, res, path[i], path[j])
            if np.all(np.isfinite(c)) and float(c.max()) <= sub_max + 1e-9:
                j_best = j
            else:
                break       # 처음 막히는 곳까지만 (O(n²) 방지)
        out.append(path[j_best])
        i = j_best
    return np.array(out)


def chaikin(path: np.ndarray, iters: int) -> np.ndarray:
    """Chaikin 모서리 깎기 (2차 B-spline 으로 수렴). 양 끝점 고정."""
    p = np.asarray(path, dtype=float)
    for _ in range(max(0, iters)):
        if len(p) < 3:
            break
        q = 0.75 * p[:-1] + 0.25 * p[1:]
        r = 0.25 * p[:-1] + 0.75 * p[1:]
        mid = np.empty((2 * (len(p) - 1), 2))
        mid[0::2], mid[1::2] = q, r
        p = np.vstack([p[0], mid[1:-1], p[-1]])
    return p


def resample(path: np.ndarray, ds: float) -> np.ndarray:
    if path is None or len(path) < 2:
        return path
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < 1e-9:
        return path[:1]
    t = np.append(np.arange(0.0, s[-1], ds), s[-1])
    return np.column_stack([np.interp(t, s, path[:, 0]), np.interp(t, s, path[:, 1])])


def postprocess(path: np.ndarray, cost: np.ndarray, res: float,
                smooth_iters: int, ds: float) -> np.ndarray:
    """shortcut → Chaikin → 충돌 재검사(실패 시 다듬기 전 경로) → 재샘플."""
    pruned = shortcut_prune(path, cost, res)
    smooth = chaikin(pruned, smooth_iters)
    if not math.isfinite(path_cost(smooth, cost, res)):
        smooth = pruned
    return resample(smooth, ds)
