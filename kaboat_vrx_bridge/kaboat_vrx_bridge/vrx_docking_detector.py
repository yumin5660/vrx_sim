"""vrx_docking_detector — 원본 도킹 검출 노드를 **고치지 않고** 감싸서 VRX 에 맞춘다.

원본: ugv_docking_pkg/docking_3bay_pc2_ransac_flight_ver2.DockingDetectorPC2Ransac
  (안쪽 벽 RANSAC → 벽 방향 깊이 프로파일 → 파인 구간 = 베이 → 스무딩 → 잠금 → /fmu/in/docking_test_param)

감싸서 바꾸는 것 다섯 (4: RViz 마커 시각을 점군 시각으로 — 2026-12-04, 5: 격벽 높이를 4번째로 높은 구간으로 — 2026-12-12)
  1) 목표 베이 번호를 파라미터(bay.target_idx, 시작 때 고정)가 아니라
     /docking/target_bay_idx (표식 검출기) 에서 받는다. 번호를 모르면(-1) 검출을 미룬다.
     원본도 '이거 아님!!!' 주석으로 같은 연결을 예고해 두었다.
  2) 베이 순서를 **라이다 왼쪽 → 오른쪽** (y 큰 쪽부터) 으로 다시 정렬한다.
     원본은 벽 방향 벡터(고유벡터) 부호 순서라 실행마다 좌우가 뒤집힐 수 있고,
     표식 번호(화면 왼쪽 → 오른쪽)와 맞추려면 이 정렬이 필요하다.
  3) 깊이 프로파일의 **안쪽 빈 구간을 안쪽 벽(포켓)으로 채운다** — find_bays_pocket 를 그대로 옮기고 이 한 줄만 더함.
     해양누리 도크는 격벽이 7 m 로 길어서, 12 m 앞에서 보면 격벽 뒤 안쪽 벽이 3 m 가까이 가려진다.
     원본은 빈 구간을 '포켓 아님'으로 봐서 옆 베이가 4 m 조각으로 잘리고(폭 미달로 탈락) 중심도 2 m 어긋났다.
     빈 구간은 격벽 그림자일 수밖에 없으므로(격벽 앞끝은 항상 보임) 안쪽 벽 깊이로 메운다.
     실차 스테이션(격벽 돌출 0.5 m)에서는 그림자가 거의 없어 원본과 결과가 같다.

나머지(파라미터 · 잠금 · 발행)는 원본 그대로. 입력 라이다는 런치에서 /livox/lidar 를 리매핑한다.
"""
import math

import numpy as np
import rclpy
from std_msgs.msg import Int32

from ugv_docking_pkg.docking_3bay_pc2_ransac_flight_ver2 import DockingDetectorPC2Ransac
from ugv_docking_pkg.marker_viz import build_markers


class VrxDockingDetector(DockingDetectorPC2Ransac):
    def __init__(self):
        super().__init__()
        self._target_known = False
        self.create_subscription(Int32, '/docking/target_bay_idx', self._cb_target, 10)
        self.get_logger().info('VRX 래퍼: 목표 베이는 /docking/target_bay_idx 에서, 베이 순서는 왼쪽→오른쪽')

    def _cb_target(self, msg):
        idx = int(msg.data)
        if idx < 0:
            return
        if not self._target_known or idx != self.target_bay:
            self.get_logger().info(f'목표 베이 = {idx} (왼쪽부터 0)')
            if self._target_known and idx != self.target_bay:
                self._reset_state()            # 목표가 바뀌면 스무딩/잠금을 처음부터
            self.target_bay = idx
            self._target_known = True

    def cloud_callback(self, msg):
        self._viz_stamp = msg.header.stamp     # RViz 마커 시각 = 점군 시각(시뮬 시각). 원본은 노드 벽시계를 찍어 TF 조회가 실패함
        if self.mission_active and not self._target_known:
            self.get_logger().info('목표 베이 번호 대기 중 (/docking/target_bay_idx)', throttle_duration_sec=2.0)
            return
        super().cloud_callback(msg)

    def _pub_viz(self, points, bays, status, locked=False):
        """원본 _pub_viz 와 같고 시각만 다르다 — 마지막 점군의 header.stamp 를 쓴다."""
        if not self.viz_enable: return
        stamp = getattr(self, "_viz_stamp", None) or self.get_clock().now().to_msg()
        self.marker_pub.publish(build_markers(stamp, self.viz_frame, points, bays, self.target_bay, status, locked))

    def find_bays_pocket(self, points):
        bays = self._find_bays_pocket_fill(points)
        bays.sort(key=lambda b: -float(b['idx'][1]))     # 라이다 y(좌현 +) 큰 쪽 = 왼쪽부터
        return bays

    def _find_bays_pocket_fill(self, points):
        """원본 find_bays_pocket 과 같은 절차. '# [VRX]' 표시한 곳만 다르다."""
        bays = []
        P = np.asarray(points, dtype=float)
        if len(P) < 30: return bays

        # 1) 안쪽 벽 직선 — 먼 점들만으로 RANSAC
        dist = np.linalg.norm(P, axis=1)
        far = P[dist > np.percentile(dist, 40)]
        if len(far) < 10: return bays
        M = len(far)
        i1 = self._rng.integers(0, M, self.ransac_iter)
        i2 = self._rng.integers(0, M, self.ransac_iter)
        ok = i1 != i2
        if not ok.any(): return bays
        p1 = far[i1[ok]]; v = far[i2[ok]] - p1
        L = np.linalg.norm(v, axis=1)
        ok2 = L > 1.0
        if not ok2.any(): return bays
        p1, vh = p1[ok2], v[ok2] / L[ok2, None]
        nh_all = np.stack([-vh[:, 1], vh[:, 0]], axis=1)
        cst = -np.einsum('hd,hd->h', nh_all, p1)
        d = np.abs(far @ nh_all.T + cst[None, :])
        h = int(np.argmax((d < self.wall_thr).sum(axis=0)))
        inl = far[d[:, h] < self.wall_thr]
        if len(inl) < 10: return bays
        q = inl - inl.mean(axis=0)
        _w, _V = np.linalg.eigh(q.T @ q)
        v_hat = _V[:, np.argmax(_w)]
        p0 = inl.mean(axis=0)
        n_hat = np.array([-v_hat[1], v_hat[0]])
        if np.dot(n_hat, p0) < 0: n_hat = -n_hat

        # 2) 벽 방향 깊이 프로파일
        s = (P - p0) @ v_hat
        dep = (P - p0) @ n_hat
        m = (dep > -3.0) & (dep < 0.4)
        s, dep = s[m], dep[m]
        if len(s) < 30: return bays
        bins = np.arange(s.min(), s.max() + self.bin_w, self.bin_w)
        bidx = np.clip(np.digitize(s, bins) - 1, 0, len(bins) - 1)
        prof = np.full(len(bins), np.nan)
        for k in range(len(bins)):
            vv = dep[bidx == k]
            if len(vv) >= 3: prof[k] = -np.percentile(vv, 5)
        okb = ~np.isnan(prof)
        if okb.sum() < 8: return bays

        # 3) 포켓(낮음) vs 격벽(높음)
        # [VRX] 격벽 높이 = 90백분위만 쓰면 격벽 구간이 전체의 10% 안팎일 때 바닥 쪽으로 끌려 내려간다
        #   (2026-12-12 README 시연: 900점 고정 점군에서 깊이 1.13 < 1.5 로 3분 넘게 못 찾음).
        #   베이 3개면 격벽은 4개 → '4번째로 높은 구간' 은 격벽 높이를 보장한다
        tip = np.nanpercentile(prof, 90); base = np.nanpercentile(prof, 10)
        if okb.sum() >= 4: tip = max(tip, float(np.sort(prof[okb])[-4]))
        depth = tip - base
        if depth < self.pocket_depth_min: return bays
        # [VRX] 양 끝 사이의 빈 구간 = 격벽 그림자 → 안쪽 벽 깊이(base)로 메움
        idx_ok = np.flatnonzero(okb)
        inner = np.zeros(len(prof), bool); inner[idx_ok[0]:idx_ok[-1] + 1] = True
        fill = inner & ~okb
        prof[fill] = base
        okb = okb | fill
        is_bay = okb & (prof < base + depth * 0.5)

        # 4) 연속 구간 → 포켓 후보
        runs = []; k = 0
        while k < len(is_bay):
            j = k
            while j < len(is_bay) and is_bay[j] == is_bay[k]: j += 1
            runs.append((bool(is_bay[k]), k, j)); k = j
        cands = []
        for b, a, z in runs:
            if not b: continue
            w = (z - a) * self.bin_w
            if not (self.bay_w_min <= w <= self.bay_w_max): continue
            if a == 0 or z >= len(is_bay): continue
            cands.append((a, z, w))

        # 5) 후보가 3개를 넘으면 폭이 가장 고른 연속 3개
        NB = 3
        if len(cands) > NB:
            best, bs = None, 1e9
            for k in range(len(cands) - NB + 1):
                grp = cands[k:k + NB]
                ws = np.array([g[2] for g in grp])
                sp = float(ws.max() - ws.min())
                if sp < bs: bs, best = sp, grp
            cands = best

        for a, z, w in cands[:NB]:
            sc = (bins[a] + bins[min(z, len(bins) - 1)]) / 2.0
            inner_pt = p0 + v_hat * sc
            wp = inner_pt - n_hat * self.approach_dist
            bays.append({'idx': inner_pt, 'wp': wp,
                         'psi': float(math.atan2(n_hat[1], n_hat[0])), 'width': w})
        return bays


def main():
    rclpy.init()
    n = VrxDockingDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
