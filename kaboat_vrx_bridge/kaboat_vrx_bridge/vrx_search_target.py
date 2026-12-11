"""vrx_search_target — 탐색 구간: 지정 색 원통 부표를 찾아 월드 중심과 선회 방향을 낸다 (2026-11-26)

Simulink Loitering(SL mode 4 = ROS operation_mode 2)이 이 값으로 반경 5 m 원을 1바퀴 돈다.
2026-12-04 3색 선회: 부표 셋을 차례로 1바퀴씩 (순서는 Simulink term_project_script_1.m 의 search_order).
  /usv/cmd/search_color (std_msgs/Int32, 1 빨강 2 초록 3 노랑) 를 받으면 그 색으로 바꾸고 잠금을 비운다.
  받기 전에는 target_color 파라미터 (런치 search_color).
규정: 빨강·초록 = 우현선회(시계, dir +1), 노랑 = 좌현선회(반시계, dir -1).

  구독  image_topic (전방 카메라 rgb8), cloud_topic (/vrx/points_level: 라이다 원점·수평, z = 수면 위 높이)
        /usv/state/position_ned, /usv/state/heading (NED, CW+), /fmu/out/operation_mode (best effort)
  발행  /usv/search/target  std_msgs/Float64MultiArray  [valid, E, N, dir, color]  월드 ENU 순서
                             (도킹 /usv/docking/target 과 같은 순서) color 1 빨강 2 초록 3 노랑. 5 Hz
        valid 는 한 번 잠기면 모드 2 동안 유지 — 선회 중엔 부표가 카메라 옆으로 빠지므로
        valid 0.5 = 접근 단서: 카메라로만 봤고 라이다는 아직 못 맞힘 (VRX 라이다는 42 m 초록에 점 0) →
                    E, N 은 그 방위 hint_dist_m 앞 점. Simulink 가 그쪽으로 다가가다 라이다로 잠기면 1

판정 (2026-11-26 VRX 실측: 원통 r 0.6 · 높이 2 m, 8 m 에서 영상 64×110 px, 라이다 수면 위 0.30~1.75 m,
       16 m 에선 0.64~1.20 m — 멀면 윗부분만 맞음)
  1) 카메라: 지정 색 HSV 덩어리 중 면적 ≥ min_area_px, 세로/가로 ≥ min_aspect (구형 부표 ≈ 1, 원통 ≈ 1.7)
     → 방위 = atan((cx − u)/fx) (핀홀, 좌 +). 카메라와 라이다는 좌우 위치가 같다 (calib_vrx.yaml)
  2) 라이다: 높이 z_min~z_max, 거리 min_r~max_r 점을 각도순으로 묶어(간격 > cluster_gap_m 이면 끊음)
     그 방위를 포함하는 가장 가까운 묶음. 폭 ≤ max_width_m (도크 벽 · 경계 로프 거름), 점 ≥ min_points
     (수면 고리: 맨 아래 빔이 7.7 m 에서 수면을 때림 → z_min 0.3 으로 거름)
  3) 월드 NED 로 바꿔 쌓고, 최근 hit 들의 중앙값에서 lock_radius_m 안인 것이 need_hits 개면 잠금
  4) (2026-12-11, M19) 덩어리가 물에 떠 있는가 — M19 에서 도킹 초록 동그라미 표식(판 아래끝 수면 위 2.1 m)을
     비스듬히 본 가는 조각이 세로비를 통과해, 도킹 칸막이 끝을 초록 부표로 잠가 벽에 박혔다
     a) 아랫변이 수평선(cy) 아래 — 카메라가 수면 위 ~1.5 m 라 떠 있는 부표의 아랫변은 거리와 무관하게 수평선 아래.
        표식판은 카메라보다 높아 늘 위. 실측: 부표 +7~+95 px, 오검출 −18~−29 px → horizon_tol_px 8
     b) 라이다 거리 d 에서 기대 높이 fy·2.0/d 대비 덩어리 높이 ≥ h_ratio_min — 부표 0.91~1.09, 오검출 0.23~0.45
     a 는 카메라 단서(valid 0.5)에도 적용, b 는 라이다가 맞혔을 때만. 탐침: TP_test/search_blob_probe.py
     c) 카메라 단서는 같은 월드 방위(±hint_bearing_tol_deg)로 hint_persist_s 이상 이어져야 냄 — 출렁임·순간 튐 거름
        재현 시험: TP_test/search_m19_repro.sh
  이런 것과 헷갈리지 않게: 도킹 표식(빨강·초록, 넓은 벽 위), 1구간 게이트 구형 부표(빨강·초록, 세로비 1),
  주황 기둥·링, 노란 경계 로프(낮음), 장애물 진입 게이트(30 m 넘게 떨어짐)
"""
import math

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from px4_msgs.msg import OperationMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Float32, Float64MultiArray, Int32

import cv2

HSV = {'red': [((0, 120, 70), (8, 255, 255)), ((170, 120, 70), (179, 255, 255))],
       'green': [((40, 80, 40), (85, 255, 255))],
       'yellow': [((19, 120, 70), (35, 255, 255))]}
COLOR_ID = {'red': 1, 'green': 2, 'yellow': 3}


def parse_xyz(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    if n == 0 or not all(k in off for k in 'xyz'):
        return np.empty((0, 3), np.float32)
    dt = np.dtype({'names': list('xyz'), 'formats': ['<f4'] * 3,
                   'offsets': [off['x'], off['y'], off['z']], 'itemsize': m.point_step})
    a = np.frombuffer(bytes(m.data), dt, count=min(n, len(m.data) // m.point_step))
    return np.column_stack([a['x'], a['y'], a['z']]).astype(np.float64)


def find_cam(d):
    """yaml 어디에 있든 cam_fx · cam_cx 를 찾는다 (calib_vrx.yaml 은 buoy_avoidance.ros__parameters 아래)."""
    if isinstance(d, dict):
        if 'cam_fx' in d and 'cam_cx' in d:
            return d
        for v in d.values():
            r = find_cam(v)
            if r:
                return r
    return None


class SearchTarget(Node):
    def __init__(self):
        super().__init__('vrx_search_target')
        P = {'target_color': 'red', 'active_mode': 2,
             'image_topic': '/wamv/sensors/cameras/front_camera_sensor/optical/image_raw',
             'cloud_topic': '/vrx/points_level', 'calib_file': '',
             'min_area_px': 60, 'min_aspect': 1.3,
             'z_min_m': 0.3, 'z_max_m': 2.6, 'min_r_m': 2.0, 'max_r_m': 45.0,
             'hint_dist_m': 15.0, 'hint_timeout_s': 1.5,
             'cluster_gap_m': 0.6, 'max_width_m': 1.6, 'min_points': 3, 'bearing_tol_deg': 4.0,
             'lidar_offset_x_m': 0.70, 'radius_push_m': 0.6,
             'need_hits': 5, 'lock_radius_m': 1.5, 'max_hits': 40, 'rate_hz': 5.0,
             'horizon_tol_px': 8.0, 'buoy_height_m': 2.0, 'h_ratio_min': 0.6,
             'hint_persist_s': 0.8, 'hint_bearing_tol_deg': 5.0}
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in P}
        self.color = str(self.p['target_color']).lower()
        if self.color not in HSV:
            raise ValueError(f'target_color={self.color} — red / green / yellow')
        self.dir = -1.0 if self.color == 'yellow' else 1.0
        cam = None
        if self.p['calib_file']:
            with open(self.p['calib_file']) as f:
                cam = find_cam(yaml.safe_load(f))
        self.fx = float(cam['cam_fx']) if cam else 358.5063
        self.cx = float(cam['cam_cx']) if cam else 512.0

        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, self.p['image_topic'], self.cb_img, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.p['cloud_topic'], self.cb_cloud, qos_profile_sensor_data)
        self.create_subscription(Point, '/usv/state/position_ned', self.cb_pos, be)
        self.create_subscription(Float32, '/usv/state/heading', self.cb_hdg, be)
        self.create_subscription(OperationMode, '/fmu/out/operation_mode', self.cb_mode, be)
        self.create_subscription(Int32, '/usv/cmd/search_color', self.cb_color, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/usv/search/target', 10)
        self.create_timer(1.0 / float(self.p['rate_hz']), self.tick)

        self.mode = None
        self.pos = None
        self.hdg = None
        self.cloud = None
        self.hits = []            # 월드 NED (N, E)
        self.n_rej_hor = 0; self.n_rej_h = 0; self.t_rej_log = 0.0
        self.hint_cand = None     # (월드 방위, 처음 본 시각)
        self.lock = None          # (N, E)
        self.hint = None          # 카메라만 본 방위로 hint_dist_m 앞 (N, E)
        self.t_hint = 0.0
        self.get_logger().info(f'목표 색 {self.color} (dir {self.dir:+.0f}), 모드 {self.p["active_mode"]} 일 때만, '
                               f'fx {self.fx:.1f} cx {self.cx:.1f}')

    def cb_pos(self, m):
        self.pos = (m.x, m.y)

    def cb_hdg(self, m):
        self.hdg = float(m.data)

    def cb_cloud(self, m):
        self.cloud = parse_xyz(m)

    def cb_color(self, m):
        name = {v: k for k, v in COLOR_ID.items()}.get(int(m.data))
        if name is None or name == self.color:
            return
        self.color = name
        self.dir = -1.0 if name == 'yellow' else 1.0
        self.hits, self.lock, self.hint = [], None, None
        self.hint_cand = None
        self.get_logger().info(f'다음 색 {name} (dir {self.dir:+.0f}) — 잠금 초기화')

    def cb_mode(self, m):
        new = int(round(m.operation_mode))
        if new != self.mode:
            if new == self.p['active_mode']:
                self.hits, self.lock, self.hint = [], None, None
                self.get_logger().info(f'모드 {new} — 탐색 시작 (초기화)')
            self.mode = new

    @property
    def active(self):
        return self.mode == int(self.p['active_mode'])

    # ── 카메라: 지정 색 · 세로로 긴 덩어리 → 방위들 ─────────────────────────
    def blobs(self, m):
        if m.encoding not in ('rgb8', 'bgr8'):
            return []
        im = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        bgr = cv2.cvtColor(im, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else im
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mk = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in HSV[self.color]:
            mk |= cv2.inRange(hsv, lo, hi)
        k, _, st, cen = cv2.connectedComponentsWithStats(mk)
        out = []
        for i in range(1, k):
            a, w, h = st[i, cv2.CC_STAT_AREA], st[i, cv2.CC_STAT_WIDTH], st[i, cv2.CC_STAT_HEIGHT]
            if a >= self.p['min_area_px'] and h >= self.p['min_aspect'] * w:
                bottom = st[i, cv2.CC_STAT_TOP] + h
                if bottom < m.height / 2.0 - self.p['horizon_tol_px']:
                    self.n_rej_hor += 1                     # 4a: 수평선 위에 뜬 덩어리 (표식판 등)
                    continue
                out.append((a, math.atan2(self.cx - cen[i][0], self.fx), h))
        return [(b, h) for _, b, h in sorted(out, reverse=True)]

    # ── 라이다: 그 방위의 좁은 묶음 → 라이다 프레임 중심 ──────────────────────
    def lidar_at(self, brg):
        X = self.cloud
        if X is None or len(X) == 0:
            return None
        p = self.p
        r = np.hypot(X[:, 0], X[:, 1])
        k = (X[:, 2] >= p['z_min_m']) & (X[:, 2] <= p['z_max_m']) & (r >= p['min_r_m']) & (r <= p['max_r_m'])
        if not k.any():
            return None
        xy = X[k, :2]
        b = np.arctan2(xy[:, 1], xy[:, 0])
        o = np.argsort(b); xy, b = xy[o], b[o]
        gaps = np.flatnonzero(np.hypot(*np.diff(xy, axis=0).T) > p['cluster_gap_m'])
        starts, ends = np.r_[0, gaps + 1], np.r_[gaps + 1, len(xy)]
        tol = math.radians(p['bearing_tol_deg'])
        best = None
        for s, e in zip(starts, ends):
            if e - s < p['min_points']:
                continue
            c = xy[s:e]
            if not (b[s] - tol <= brg <= b[e - 1] + tol):
                continue
            width = float(np.hypot(np.ptp(c[:, 0]), np.ptp(c[:, 1])))   # 바운딩 박스 대각선 (원통 ≈ 1.3 m)
            if width > p['max_width_m']:
                continue
            m = c.mean(axis=0)
            d = float(np.hypot(*m))
            if best is None or d < best[0]:
                best = (d, m)
        if best is None:
            return None
        d, m = best
        return m * (d + p['radius_push_m']) / d          # 보이는 면 → 원통 중심

    def to_world(self, c):
        x = c[0] + self.p['lidar_offset_x_m']; y = c[1]
        h = self.hdg
        return (self.pos[0] + x * math.cos(h) + y * math.sin(h), self.pos[1] + x * math.sin(h) - y * math.cos(h))

    def cb_img(self, m):
        if not self.active or self.pos is None or self.hdg is None:
            return
        bl = self.blobs(m)
        if bl and self.lock is None:
            # 접근 단서: 가장 큰 덩어리 방위로 hint_dist_m 앞 점 (라이다가 아직 못 맞히는 먼 부표 — 42 m 초록)
            h = self.hdg - bl[0][0]                           # NED 방위 (좌 + 방위를 빼야 CW+)
            now = self.get_clock().now().nanoseconds * 1e-9
            c = self.hint_cand
            if c is None or abs(math.atan2(math.sin(h - c[0]), math.cos(h - c[0]))) > \
                    math.radians(self.p['hint_bearing_tol_deg']):
                self.hint_cand = (h, now)                     # 새 방위 — 다시 셈
            elif now - c[1] >= self.p['hint_persist_s']:
                d = self.p['hint_dist_m']
                self.hint = (self.pos[0] + d * math.cos(h), self.pos[1] + d * math.sin(h))
                self.t_hint = now
        for brg, hpx in bl:
            c = self.lidar_at(brg)
            if c is None:
                continue
            d = float(np.hypot(*c)) - self.p['radius_push_m']       # 보이는 면까지
            if d > 0 and hpx < self.p['h_ratio_min'] * self.fx * self.p['buoy_height_m'] / d:
                self.n_rej_h += 1                                    # 4b: 그 거리의 2 m 원통보다 너무 작음
                continue
            w = self.to_world(c)
            if self.lock is not None and math.hypot(w[0] - self.lock[0], w[1] - self.lock[1]) > 3.0:
                continue                                   # 잠긴 뒤엔 다른 물체로 튀지 않게
            self.hits.append(w); self.hits = self.hits[-int(self.p['max_hits']):]
            break

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.active and (self.n_rej_hor or self.n_rej_h) and now - self.t_rej_log > 5.0:
            self.get_logger().info(f'{self.color} 덩어리 거름: 수평선 위 {self.n_rej_hor}, 높이 부족 {self.n_rej_h} (5 s)')
            self.n_rej_hor = 0; self.n_rej_h = 0; self.t_rej_log = now
        valid = 0.0
        if self.active and self.hits:
            H = np.array(self.hits)
            med = np.median(H, axis=0)
            near = H[np.hypot(*(H - med).T) <= self.p['lock_radius_m']]
            if len(near) >= self.p['need_hits']:
                est = np.median(near, axis=0)
                if self.lock is None:
                    self.get_logger().info(f'{self.color} 부표 잠금: 동 {est[1]:.2f} 북 {est[0]:.2f} ({len(near)} hits)')
                self.lock = (float(est[0]), float(est[1]))
        N, E = 0.0, 0.0
        if self.active and self.lock is not None:
            valid = 1.0; N, E = self.lock
        elif self.active and self.hint is not None and \
                self.get_clock().now().nanoseconds * 1e-9 - self.t_hint < self.p['hint_timeout_s']:
            valid = 0.5; N, E = self.hint                    # 카메라만 — Simulink 는 그쪽으로 다가간다
        msg = Float64MultiArray()
        msg.data = [valid, E, N, self.dir, float(COLOR_ID[self.color])]
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    n = SearchTarget()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
