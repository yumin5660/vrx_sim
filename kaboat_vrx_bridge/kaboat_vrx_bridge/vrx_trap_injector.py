"""vrx_trap_injector — 시험 전용: 장애물 구간에서 일부러 갇힘·맴돌기를 만든다 (2026-12-01)

목적: Jev 감독 노드(vrx_jev_supervisor)가 실제로 갇힌 상황을 잡는지 확인. 미션에는 안 씀.
      런치 인자 trap_test:=true 일 때만 뜨고, 그때 rw 계획기 출력이 /kaboat/rw_raw/* 로 돌려진다.
      평소엔 /kaboat/rw_raw/* → /kaboat/rw/* 를 그대로 넘기는 중계일 뿐.

maze 단계(/rw_front/phase == 2)에 들어가고 delay_s 뒤:
  push   push_s 동안 — 라이다 앞쪽(±push_fov_deg)에서 가장 가까운 물체 쪽 절대 선수각, u = push_u 로 명령
                       (맵 좌표 안 씀: 그 순간 보이는 장애물로 밀어붙임)
  free   gap_s  동안 — 원래 계획기 명령 (회복되는지 보기)
  wiggle wiggle_s 동안 — 선수각을 지금 방향 ±wiggle_deg 로 wiggle_period_s 마다 번갈아, u = wiggle_u (맴돌기)
  이후   원래 계획기 명령
단계 전환은 /trap/state (Int32: 0 pass, 1 push, 2 free, 3 wiggle, 4 done) 로 발행 → 감독 노드 CSV 와 맞춰 보기용.
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32, Int32

from kaboat_vrx_bridge.vrx_jev_supervisor import parse_xyz


class TrapInjector(Node):
    def __init__(self):
        super().__init__('vrx_trap_injector')
        P = {'delay_s': 20.0, 'push_s': 25.0, 'push_u': 1.0, 'push_fov_deg': 60.0,
             'gap_s': 20.0, 'wiggle_s': 30.0, 'wiggle_u': 0.8, 'wiggle_deg': 80.0, 'wiggle_period_s': 4.0,
             'min_r_m': 1.5, 'max_r_m': 20.0, 'min_z_m': -0.15, 'max_z_m': 2.5}
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in P}
        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Twist, '/kaboat/rw_raw/command', self.cb_cmd, 10)
        self.create_subscription(Bool, '/kaboat/rw_raw/oa_flag', self.cb_flag, 10)
        self.create_subscription(Int32, '/rw_front/phase', self.cb_phase, 10)
        self.create_subscription(Float32, '/usv/state/heading', lambda m: setattr(self, 'hdg', float(m.data)), be)
        self.create_subscription(PointCloud2, '/vrx/points_level', lambda m: setattr(self, 'cloud', m), be)
        self.pub_cmd = self.create_publisher(Twist, '/kaboat/rw/command', 10)
        self.pub_flag = self.create_publisher(Bool, '/kaboat/rw/oa_flag', 10)
        self.pub_state = self.create_publisher(Int32, '/trap/state', 10)
        self.hdg = None
        self.cloud = None
        self.t_maze = None
        self.state = 0
        self.wig_center = None
        self.push_yaw = None
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'시험 전용 갇힘 주입기 — maze 시작 {self.p["delay_s"]} s 뒤 push {self.p["push_s"]} s, '
                               f'free {self.p["gap_s"]} s, wiggle {self.p["wiggle_s"]} s')

    def cb_phase(self, m):
        if int(m.data) == 2 and self.t_maze is None:
            self.t_maze = time.monotonic()
            self.get_logger().info('maze 시작 — 시계 시작')

    def cb_cmd(self, m):
        if self.state in (0, 2, 4):
            self.pub_cmd.publish(m)

    def cb_flag(self, m):
        if self.state in (0, 2, 4):
            self.pub_flag.publish(m)

    def _nearest_front_yaw(self):
        """앞쪽에서 가장 가까운 물체의 절대 NED 선수각 (없으면 지금 선수각)."""
        if self.cloud is None or self.hdg is None:
            return self.hdg
        p = self.p
        xyz = parse_xyz(self.cloud)
        r = np.hypot(xyz[:, 0], xyz[:, 1])
        rel = np.arctan2(-xyz[:, 1], xyz[:, 0])            # 우현 + (NED 선수각 증가 방향)
        k = (np.isfinite(xyz).all(1) & (xyz[:, 2] >= p['min_z_m']) & (xyz[:, 2] <= p['max_z_m'])
             & (r > p['min_r_m']) & (r < p['max_r_m']) & (np.abs(rel) <= math.radians(p['push_fov_deg'])))
        if not k.any():
            return self.hdg
        i = int(np.argmin(np.where(k, r, np.inf)))
        return self.hdg + float(rel[i])

    def tick(self):
        if self.t_maze is None:
            return
        p = self.p
        e = time.monotonic() - self.t_maze - p['delay_s']
        b1, b2, b3 = p['push_s'], p['push_s'] + p['gap_s'], p['push_s'] + p['gap_s'] + p['wiggle_s']
        st = 0 if e < 0 else 1 if e < b1 else 2 if e < b2 else 3 if e < b3 else 4
        if st != self.state:
            self.get_logger().warn(f'[시험] 단계 {self.state} → {st} ({["pass", "push", "free", "wiggle", "done"][st]})')
            self.state = st
            if st == 1:
                self.push_yaw = self._nearest_front_yaw()      # 처음 고른 물체 쪽으로 고정
            if st == 3:
                self.wig_center = self.hdg
        self.pub_state.publish(Int32(data=st))
        if st == 1 and self.push_yaw is not None:
            c = Twist(); c.linear.x = float(p['push_u']); c.angular.z = float(self.push_yaw)
            self.pub_cmd.publish(c); self.pub_flag.publish(Bool(data=True))
        elif st == 3 and self.wig_center is not None:
            sgn = 1.0 if int((e - b2) / p['wiggle_period_s']) % 2 == 0 else -1.0
            c = Twist(); c.linear.x = float(p['wiggle_u'])
            c.angular.z = float(self.wig_center + sgn * math.radians(p['wiggle_deg']))
            self.pub_cmd.publish(c); self.pub_flag.publish(Bool(data=True))


def main(args=None):
    rclpy.init(args=args)
    n = TrapInjector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
