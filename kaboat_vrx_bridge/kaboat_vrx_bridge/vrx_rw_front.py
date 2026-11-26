"""vrx_rw_front — rolling window 계획기(NUC 원본) 앞뒤에 붙는 어댑터 (2026-11-26)

3) 게이트 중재 (buoy_arbiter, 2026-11-26) — Simulink 는 장애물 구간 내내 mode 3 하나만 낸다.
   부표 노드(원본)는 모드와 무관하게 항상 인지하고, /fmu/out/operation_mode 대신 /rw_front/buoy_mode 를 듣는다.
   mode 3 안에서 이 노드가 단계를 나눈다:
     entry : 부표 노드에 5 를 주고 그 명령을 넘김 → 부표 노드 oa_flag 가 True 였다가 False 가 되면(통과) maze
             (WP2 링(표시물)이 rw 지도에서 출발점을 닫힌 벽으로 둘러싸 진입이 비스듬해지던 문제 — O3·O5)
     maze  : rw 계획기 명령을 넘김. /buoy/gate_visible 이 gate_hold_s 동안 계속 True 이고 maze 가 maze_min_s 이상이면 exit
             단, 진입을 '통과'(True→False)로 끝낸 경우에만. 시간 초과로 maze 에 왔으면 아직 진입 게이트가 보일 수 있어서
             (부표 노드의 통과 기억이 없음) 종료 게이트로 착각한다 (O6 준비 중 실제로 일어남) → 그땐 끝까지 rw
     exit  : 다시 부표 노드 → 통과하면 done
     done  : rw 계획기 (종료 게이트 너머 WP 까지)
   다른 Simulink 모드에서는 모드를 그대로 부표 노드에 전달하고, 5 일 때만 부표 명령을 넘긴다 (1구간 그대로).
   /kaboat/vfh/* 에 쓰는 것은 이 노드 하나뿐이다 (부표 → /kaboat/buoy/*, rw → /kaboat/rw/*).

⚠ 2) 직선은 use_lines:=false 가 기본 — O3(링 현·대각선 → 진입 부표 0.01 m), O4(갇힘, 3열 벽 접촉)에서
  순정 계획기(O2)보다 나빴다. 원인: 복셀을 모드 3 동안 영구 누적 + 직선을 매 스캔 다시 주입 → 오도메트리 점프(30 s 주기,
  1~2 m)로 어긋난 벽이 영원히 남아 직선이 부채꼴로 퍼지고 통로를 좁힌다. 계획기 자체 격자는 보이는 링을 1.5 s 에 잊어서 안 쌓인다.

하는 일
  1) 모드 게이팅: operation_mode == active_mode(3) 일 때만
       - 점군을 계획기로 넘긴다 → 국소 매핑은 장애물 구간에서만 (탐색 노랑 부표·다른 구간 물체가 지도에 안 들어감)
       - 계획기 명령을 /kaboat/vfh/* 로 넘긴다 → 부표 모드(5) 출력과 안 부딪힘
     모드 3 에 새로 들어올 때 누적 지도와 직선을 비운다.
  2) 직선 사전지식: 해양누리 장애물 구간의 차단벽과 경계 로프는 직선의 조합이다.
       모드 3 동안 점을 월드(NED) 복셀로 쌓고 1 s 마다 순차 RANSAC 으로 직선을 뽑는다.
       인라이어를 선 위로 투영해 간격 > split_gap_m 에서 자르고, 길이·밀도 조건을 넘는 선분만 남긴다.
       → 남은 선분 위에 synth_step_m 간격으로 가짜 점을 찍어 원래 점군에 더한다.
       효과: 경계 부표(3 m 간격) 사이가 이어지고, 라이다 사각(차단벽은 라이다 5.8 m 안에서 사라짐)에서도 벽이 유지된다.
       split_gap_m(3.5) < 진입·종료구(12 m)·가장 좁은 통로(7.2 m) 라서 열린 곳은 닫지 않는다.
       돔 펜더·기둥(원)은 길이 조건(min_len_m)에 걸려 직선이 되지 않고 원래 점으로만 남는다.
       (2026-11-26 O3) 조건이 느슨하면(인라이어 0.45, 길이 4 m) WP2 링(반지름 5 m) 현과 흩어진 점을 잇는 대각선이 생겨
       진입 게이트 초록 부표에 0.01 m 까지 붙었다 → 인라이어 0.3, 길이 6 m(링 현 ≤ 3.5 m), 1 m 칸 점유율 ≥ 0.6

  구독  in_cloud  (/vrx/points_level, 라이다 원점·수평, z = 수면 위 높이)
        /usv/state/position_ned, /usv/state/heading  (계획기와 같은 자세)
        /fmu/out/operation_mode  (vrx_simulink_bridge, best effort)
        /kaboat/rw/command, /kaboat/rw/oa_flag  (계획기 출력, 런치에서 리매핑)
  발행  out_cloud (/vrx/points_rw)  — 모드 3 일 때만, 원래 점 + 직선 가짜 점
        /kaboat/vfh/command, /kaboat/vfh/oa_flag  — 모드 3 일 때만
        /rw_front/segments  std_msgs/Float32MultiArray  [e0, n0, e1, n1, ...] ENU (기록·RViz 용)
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from px4_msgs.msg import OperationMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32


def parse_xyz(msg):
    info = {f.name: f.offset for f in msg.fields if f.name in ('x', 'y', 'z')}
    n = msg.width * msg.height
    if len(info) != 3 or n == 0:
        return np.empty((0, 3), np.float32)
    dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                   'offsets': [info['x'], info['y'], info['z']], 'itemsize': msg.point_step})
    a = np.frombuffer(bytes(msg.data), dtype=dt, count=min(n, len(msg.data) // msg.point_step))
    return np.column_stack([a['x'], a['y'], a['z']]).astype(np.float32)


def make_cloud(header, xyz):
    m = PointCloud2()
    m.header = header
    m.height, m.width = 1, len(xyz)
    m.fields = [PointField(name=k, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, k in enumerate('xyz')]
    m.is_bigendian, m.point_step = False, 12
    m.row_step = 12 * len(xyz)
    m.is_dense = True
    m.data = np.ascontiguousarray(xyz, dtype='<f4').tobytes()
    return m


class RwFront(Node):
    def __init__(self):
        super().__init__('vrx_rw_front')
        P = {'in_cloud': '/vrx/points_level', 'out_cloud': '/vrx/points_rw', 'active_mode': 3,
             'buoy_arbiter': True, 'gate_hold_s': 0.5, 'maze_min_s': 10.0, 'entry_timeout_s': 20.0,
             'use_lines': False,   # RANSAC 직선 가짜 점 (O3·O4 에서 오히려 나빠져 기본 끔, 2026-11-26)
             'lidar_offset_x_m': 0.70,                        # 계획기 lidar.offset_x_m 과 같게
             'min_z_m': -0.15, 'max_z_m': 2.5, 'min_r_m': 1.5, 'max_r_m': 25.0,   # 계획기 라이다 필터와 같게
             'voxel_m': 0.2, 'min_hits': 2,
             'fit_period_s': 1.0, 'fit_radius_m': 30.0,
             'ransac_iter': 300, 'inlier_m': 0.3, 'max_lines': 14,
             'min_inliers': 10, 'split_gap_m': 3.5, 'min_len_m': 6.0, 'min_density_per_m': 0.8,
             'min_coverage': 0.6,   # 선분을 1 m 칸으로 나눴을 때 점이 있는 칸 비율 (흩어진 점을 가로지르는 선 거르기)
             'synth_step_m': 0.15, 'synth_z_m': 0.3, 'seed': 0}
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in P}
        self.rng = np.random.default_rng(int(self.p['seed']))

        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
        sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        self.create_subscription(PointCloud2, self.p['in_cloud'], self.cb_cloud, sensor)
        self.create_subscription(Point, '/usv/state/position_ned', self.cb_pos, be)
        self.create_subscription(Float32, '/usv/state/heading', self.cb_hdg, be)
        self.create_subscription(OperationMode, '/fmu/out/operation_mode', self.cb_mode, be)
        self.create_subscription(Twist, '/kaboat/rw/command', self.cb_cmd, 10)
        self.create_subscription(Bool, '/kaboat/rw/oa_flag', self.cb_flag, 10)
        self.create_subscription(Twist, '/kaboat/buoy/command', self.cb_bcmd, 10)
        self.create_subscription(Bool, '/kaboat/buoy/oa_flag', self.cb_bflag, 10)
        self.create_subscription(Bool, '/buoy/gate_visible', self.cb_gate, 10)
        self.pub_bmode = self.create_publisher(OperationMode, '/rw_front/buoy_mode', be)
        self.pub_phase = self.create_publisher(Int32, '/rw_front/phase', 10)
        self.create_timer(0.1, self.tick)
        self.pub_cloud = self.create_publisher(PointCloud2, self.p['out_cloud'], 5)
        self.pub_cmd = self.create_publisher(Twist, '/kaboat/vfh/command', 10)
        self.pub_flag = self.create_publisher(Bool, '/kaboat/vfh/oa_flag', 10)
        self.pub_seg = self.create_publisher(Float32MultiArray, '/rw_front/segments', 1)
        self.create_timer(float(self.p['fit_period_s']), self.fit)

        self.mode = None
        self.phase = 'maze'       # mode 3 안 단계: entry / maze / exit / done
        self.t_phase = 0.0
        self.b_true = False       # 이번 부표 단계에서 부표 노드 oa_flag 가 True 였던 적
        self.gate_since = None
        self.entry_passed = False
        self.pos = None
        self.hdg = None
        self.vox = {}            # (i, j) NED 복셀 → 맞은 횟수
        self.segs = []           # [(n0, e0, n1, e1)] NED
        self.get_logger().info(f"모드 {self.p['active_mode']} 일 때만 {self.p['in_cloud']} → {self.p['out_cloud']} "
                               f"(+ RANSAC 직선), /kaboat/rw/* → /kaboat/vfh/*")

    @property
    def active(self):
        return self.mode == int(self.p['active_mode'])

    def cb_pos(self, m):
        self.pos = np.array([m.x, m.y])

    def cb_hdg(self, m):
        self.hdg = float(m.data)

    def cb_mode(self, m):
        new = int(round(m.operation_mode))
        if new != self.mode:
            was = self.active
            self.mode = new
            if self.active and not was:
                self.vox.clear()
                self.segs = []
                self.entry_passed = False
                self._set_phase('entry' if self.p['buoy_arbiter'] else 'maze')
                self.get_logger().info(f'모드 {new} — 국소 매핑 시작 (누적 지도 초기화)')
            elif was and not self.active:
                self.get_logger().info(f'모드 {new} — 국소 매핑 멈춤 (점군·명령 차단)')

    # ── 단계 / 중재 ─────────────────────────────────────────────────────
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_phase(self, ph):
        self.phase, self.t_phase, self.b_true, self.gate_since = ph, self.now(), False, None
        self.get_logger().info(f'장애물 구간 단계 → {ph}')

    def _buoy_drives(self):
        if self.mode == 5:
            return True
        return self.active and self.phase in ('entry', 'exit')

    def tick(self):
        if self.mode is None:
            return
        m = OperationMode()
        m.timestamp = self.get_clock().now().nanoseconds // 1000
        m.operation_mode = 5.0 if self._buoy_drives() else float(self.mode)
        self.pub_bmode.publish(m)
        if not self.active:
            return
        t = self.now()
        if self.phase == 'entry' and not self.b_true and t - self.t_phase > self.p['entry_timeout_s']:
            self.get_logger().warn('진입 게이트를 못 찾음 — maze 로')
            self._set_phase('maze')
        if (self.phase == 'maze' and self.entry_passed and self.gate_since is not None and t - self.t_phase >= self.p['maze_min_s']
                and t - self.gate_since >= self.p['gate_hold_s']):
            self._set_phase('exit')
        self.pub_phase.publish(Int32(data={'entry': 1, 'maze': 2, 'exit': 3, 'done': 4}[self.phase]))

    def cb_gate(self, m):
        if m.data:
            if self.gate_since is None:
                self.gate_since = self.now()
        else:
            self.gate_since = None

    def cb_bcmd(self, m):
        if self._buoy_drives():
            self.pub_cmd.publish(m)

    def cb_bflag(self, m):
        if not self._buoy_drives():
            return
        if self.mode == 3:
            if m.data:
                self.b_true = True
            elif self.b_true:                      # True → False = 게이트 통과 (또는 놓침)
                if self.phase == 'entry':
                    self.entry_passed = True
                self._set_phase('maze' if self.phase == 'entry' else 'done')
                return                             # 이 False 는 넘기지 않는다 — 곧 rw 가 이어받음
        self.pub_flag.publish(m)

    def cb_cmd(self, m):
        if self.active and not self._buoy_drives():
            self.pub_cmd.publish(m)

    def cb_flag(self, m):
        if self.active and not self._buoy_drives():
            self.pub_flag.publish(m)

    # 라이다 수평 좌표 ↔ 월드 NED  (계획기 body_to_ned 와 같은 규약: x 전방, y 좌측, heading NED CW+)
    def _to_world(self, xy):
        c, s = math.cos(self.hdg), math.sin(self.hdg)
        bx = xy[:, 0] + self.p['lidar_offset_x_m']
        by = xy[:, 1]
        return np.column_stack([self.pos[0] + bx * c + by * s, self.pos[1] + bx * s - by * c])

    def _to_lidar(self, ne):
        c, s = math.cos(self.hdg), math.sin(self.hdg)
        dn, de = ne[:, 0] - self.pos[0], ne[:, 1] - self.pos[1]
        bx = dn * c + de * s
        by = dn * s - de * c
        return np.column_stack([bx - self.p['lidar_offset_x_m'], by])

    def cb_cloud(self, msg):
        if not self.active:
            return
        if not self.p['use_lines']:
            self.pub_cloud.publish(msg)          # 그대로 통과 (게이팅만)
            return
        if self.pos is None or self.hdg is None:
            return
        p = self.p
        xyz = parse_xyz(msg)
        r2 = xyz[:, 0] ** 2 + xyz[:, 1] ** 2
        k = (np.isfinite(xyz).all(1) & (xyz[:, 2] >= p['min_z_m']) & (xyz[:, 2] <= p['max_z_m'])
             & (r2 > p['min_r_m'] ** 2) & (r2 < p['max_r_m'] ** 2))
        if k.any():
            w = self._to_world(xyz[k, :2].astype(np.float64))
            for key in map(tuple, np.floor(w / p['voxel_m']).astype(np.int64)):
                self.vox[key] = self.vox.get(key, 0) + 1
        synth = self._synth()
        out = xyz if len(synth) == 0 else np.vstack([xyz, synth])
        self.pub_cloud.publish(make_cloud(msg.header, out))

    def _synth(self):
        if not self.segs:
            return np.empty((0, 3), np.float32)
        st = self.p['synth_step_m']
        pts = []
        for n0, e0, n1, e1 in self.segs:
            L = math.hypot(n1 - n0, e1 - e0)
            t = np.linspace(0.0, 1.0, max(2, int(L / st) + 1))
            pts.append(np.column_stack([n0 + (n1 - n0) * t, e0 + (e1 - e0) * t]))
        xy = self._to_lidar(np.vstack(pts))
        r2 = (xy ** 2).sum(1)
        xy = xy[(r2 > self.p['min_r_m'] ** 2) & (r2 < self.p['max_r_m'] ** 2)]
        return np.column_stack([xy, np.full(len(xy), self.p['synth_z_m'])]).astype(np.float32)

    def fit(self):
        if not self.p['use_lines'] or not self.active or self.pos is None or not self.vox:
            return
        p = self.p
        keys = np.array([k for k, c in self.vox.items() if c >= p['min_hits']], dtype=np.float64)
        if len(keys) < p['min_inliers']:
            return
        X = (keys + 0.5) * p['voxel_m']
        X = X[np.hypot(X[:, 0] - self.pos[0], X[:, 1] - self.pos[1]) < p['fit_radius_m']]
        segs = []
        for _ in range(int(p['max_lines'])):
            if len(X) < p['min_inliers']:
                break
            i = self.rng.integers(0, len(X), size=(int(p['ransac_iter']), 2))
            i = i[i[:, 0] != i[:, 1]]
            a, b = X[i[:, 0]], X[i[:, 1]]
            d = b - a
            L = np.hypot(d[:, 0], d[:, 1])
            ok = L > 0.5
            a, d, L = a[ok], d[ok], L[ok]
            nrm = np.column_stack([-d[:, 1], d[:, 0]]) / L[:, None]
            dist = np.abs((X[None, :, 0] - a[:, None, 0]) * nrm[:, None, 0] + (X[None, :, 1] - a[:, None, 1]) * nrm[:, None, 1])
            cnt = (dist < p['inlier_m']).sum(1)
            best = int(np.argmax(cnt))
            if cnt[best] < p['min_inliers']:
                break
            inl = dist[best] < p['inlier_m']
            Q = X[inl]
            # 최소제곱으로 다듬기 (주성분 방향)
            c = Q.mean(0)
            u = np.linalg.svd(Q - c, full_matrices=False)[2][0]
            s = np.sort((Q - c) @ u)
            cuts = np.flatnonzero(np.diff(s) > p['split_gap_m'])
            for s0, s1, n_in in zip(np.r_[s[0], s[cuts + 1]], np.r_[s[cuts], s[-1]],
                                    np.diff(np.r_[0, cuts + 1, len(s)])):
                Lp = s1 - s0
                sp = s[(s >= s0) & (s <= s1)]
                cov = len(np.unique(np.floor((sp - s0) / 1.0))) / max(1.0, math.ceil(Lp))
                if (Lp >= p['min_len_m'] and n_in / max(Lp, 1e-6) >= p['min_density_per_m']
                        and cov >= p['min_coverage']):
                    q0, q1 = c + u * s0, c + u * s1
                    segs.append((q0[0], q0[1], q1[0], q1[1]))
            X = X[~inl]
        self.segs = segs
        m = Float32MultiArray()
        m.data = [float(v) for n0, e0, n1, e1 in segs for v in (e0, n0, e1, n1)]
        self.pub_seg.publish(m)


def main(args=None):
    rclpy.init(args=args)
    n = RwFront()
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
