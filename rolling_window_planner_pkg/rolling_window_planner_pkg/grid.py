"""NED 월드 고정 rolling window 점유 격자.

- 격자 인덱스: val[i, j], i = North 셀, j = East 셀. 셀 (i, j) 의 월드 셀 좌표는
  (origin[0] + i, origin[1] + j), 셀 중심 NED = (월드 셀 좌표 + 0.5) × res.
- 배가 움직이면 origin 을 셀 단위로 옮기고 겹치는 부분만 복사한다. 새로 들어온
  영역은 0(빈 셀)으로 채우고 뒤로 빠진 영역은 버린다. 120×120 복사는 수십 µs 라
  순환 버퍼 인덱싱 대신 복사를 쓴다 (동작은 같다).
- 셀 값은 0~1 신뢰도. 스캔에서 맞으면 hit_inc 만큼 올리고, 아니면 지수 decay.
  · 센서가 '지금 보고 있는' 링(memory_inner_r ~ visible_max_r) 안 셀은 빨리 decay
    (움직이는 물체·잔상 제거)
  · 그 밖(근거리 사각, 원거리)은 천천히 decay → 2.5 m 안으로 들어와 점이 사라진
    부표도 맵에 남는다.
"""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt


class RollingGrid:
    def __init__(self, size_m: float, res: float):
        self.res = float(res)
        self.n = int(round(size_m / res))
        if self.n % 2:
            self.n += 1
        self.val = np.zeros((self.n, self.n), dtype=np.float32)
        self.origin = None          # (oi, oj) 정수 월드 셀 좌표
        self._ii, self._jj = np.meshgrid(np.arange(self.n), np.arange(self.n), indexing='ij')

    # ── 좌표 ──────────────────────────────────────────────────────────────
    def recenter(self, p_ned: np.ndarray) -> None:
        c = np.floor(np.asarray(p_ned) / self.res).astype(np.int64) - self.n // 2
        new = (int(c[0]), int(c[1]))
        if self.origin is None:
            self.origin = new
            return
        di, dj = new[0] - self.origin[0], new[1] - self.origin[1]
        if di == 0 and dj == 0:
            return
        n = self.n
        out = np.zeros_like(self.val)
        if abs(di) < n and abs(dj) < n:
            # 새 인덱스 k ↔ 옛 인덱스 k + d
            out[max(0, -di):n - max(0, di), max(0, -dj):n - max(0, dj)] = \
                self.val[max(0, di):n - max(0, -di), max(0, dj):n - max(0, -dj)]
        self.val = out
        self.origin = new

    def ned_to_cell(self, ned: np.ndarray) -> np.ndarray:
        """(…,2) NED → (…,2) int 셀 인덱스 (범위 밖일 수 있음)."""
        c = np.floor(np.asarray(ned) / self.res).astype(np.int64)
        return c - np.array(self.origin, dtype=np.int64)

    def ned_to_local(self, ned: np.ndarray) -> np.ndarray:
        """NED → 격자 로컬 연속 좌표 [m] (격자 모서리 원점)."""
        return np.asarray(ned, dtype=float) - np.array(self.origin, dtype=float) * self.res

    def local_to_ned(self, loc: np.ndarray) -> np.ndarray:
        return np.asarray(loc, dtype=float) + np.array(self.origin, dtype=float) * self.res

    def in_bounds(self, cell) -> bool:
        return 0 <= cell[0] < self.n and 0 <= cell[1] < self.n

    def origin_ned(self) -> np.ndarray:
        return np.array(self.origin, dtype=float) * self.res

    # ── 갱신 ──────────────────────────────────────────────────────────────
    def update(self, pts_ned: np.ndarray, robot_ned: np.ndarray, dt: float,
               hit_inc: float, tau_visible: float, tau_memory: float,
               memory_inner_r: float, visible_max_r: float) -> None:
        if self.origin is None:
            return
        dt = max(0.0, float(dt))
        # 셀 중심과 로봇 사이 거리 → 보이는 링 / 기억 영역
        rc = (robot_ned / self.res) - np.array(self.origin, dtype=float) - 0.5   # 로봇의 셀 좌표(연속)
        d = np.hypot(self._ii - rc[0], self._jj - rc[1]) * self.res
        visible = (d >= memory_inner_r) & (d <= visible_max_r)
        if dt > 0.0:
            f_vis = math.exp(-dt / tau_visible) if tau_visible > 0 else 0.0
            f_mem = math.exp(-dt / tau_memory) if tau_memory > 0 else 1.0
            self.val *= np.where(visible, f_vis, f_mem).astype(np.float32)
        if len(pts_ned):
            cells = self.ned_to_cell(pts_ned)
            ok = (cells[:, 0] >= 0) & (cells[:, 0] < self.n) & (cells[:, 1] >= 0) & (cells[:, 1] < self.n)
            cells = np.unique(cells[ok], axis=0)
            if len(cells):
                v = self.val[cells[:, 0], cells[:, 1]] + hit_inc
                self.val[cells[:, 0], cells[:, 1]] = np.minimum(v, 1.0)

    def clear(self) -> None:
        self.val[:] = 0.0

    # ── 비용 지도 ─────────────────────────────────────────────────────────
    def costmap(self, occ_thresh: float, inflate_r: float, band_m: float,
                band_weight: float):
        """(cell_cost, dist_m, occ)

        dist_m    : 가장 가까운 점유 셀까지 거리 [m] (점유 없으면 큰 값)
        cell_cost : 1 (빈 물) ~ 1+band_weight (inflate 경계 바로 밖), inflate 안은 inf
        """
        occ = self.val >= occ_thresh
        if occ.any():
            dist = distance_transform_edt(~occ) * self.res
        else:
            dist = np.full(self.val.shape, 1e6)
        cost = np.ones(self.val.shape)
        if band_m > 0.0 and band_weight > 0.0:
            t = np.clip(1.0 - (dist - inflate_r) / band_m, 0.0, 1.0)
            cost += band_weight * t * t
        cost[dist < inflate_r] = np.inf
        return cost, dist, occ
