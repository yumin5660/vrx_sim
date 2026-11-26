#!/usr/bin/env python3
"""폐루프 시험용 가짜 배 + 가짜 라이다 (반드시 격리 도메인에서: ROS_DOMAIN_ID=77).

/vfh/command 를 받아 단순 운동학(속도 1차 지연, 선회율 제한)으로 움직이고
/usv/state/position_ned, /usv/state/heading, /livox/lidar 를 발행한다.
라이다는 근거리 사각(blind_r 안 점 제거)을 흉내 내 rolling window 기억을 시험한다.
끝나면 장애물 최소 거리와 목표 거리를 출력한다.

    python3 fake_boat_sim.py --scenario wall --duration 70
"""
import argparse
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32

SCEN = {
    # 정면 부표 줄 (1 m 간격) + 뒤쪽 부표 하나. 목표 N=30
    'wall': [(10.0, e) for e in np.arange(-3.0, 3.01, 1.0)] + [(20.0, 1.5)],
    # U자 함정 (입구가 목표 쪽 반대)
    'u': [(12.0, e) for e in np.arange(-4.0, 4.01, 0.8)]
         + [(n, -4.0) for n in np.arange(6.0, 12.0, 0.8)]
         + [(n, 4.0) for n in np.arange(6.0, 12.0, 0.8)],
}


class Sim(Node):
    def __init__(self, a):
        super().__init__('fake_boat_sim')
        self.a = a
        self.obs = np.array(SCEN[a.scenario])
        self.p = np.array([0.0, 0.0])
        self.h = 0.0
        self.u = 0.0
        self.cmd = None
        self.min_d = math.inf
        self.t = 0.0
        self.track = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, '/vfh/command', self.cb, 10)
        self.pp = self.create_publisher(Point, '/usv/state/position_ned', qos)
        self.ph = self.create_publisher(Float32, '/usv/state/heading', qos)
        self.pc = self.create_publisher(PointCloud2, '/livox/lidar', qos)
        self.create_timer(0.05, self.step)
        self.create_timer(0.1, self.cloud)

    def cb(self, m):
        self.cmd = (m.linear.x, m.angular.z)

    def step(self):
        dt = 0.05
        self.t += dt
        if self.cmd:
            u_d, yaw_d = self.cmd
            self.u += (u_d - self.u) * min(1.0, dt / 1.0)
            e = (yaw_d - self.h + math.pi) % (2 * math.pi) - math.pi
            self.h += float(np.clip(e, -math.radians(30) * dt, math.radians(30) * dt))
        self.p = self.p + self.u * dt * np.array([math.cos(self.h), math.sin(self.h)])
        self.min_d = min(self.min_d, float(np.min(np.linalg.norm(self.obs - self.p, axis=1))))
        self.track.append(self.p.copy())
        self.pp.publish(Point(x=float(self.p[0]), y=float(self.p[1]), z=0.0))
        self.ph.publish(Float32(data=float(self.h)))
        if self.t >= self.a.duration:
            raise SystemExit

    def cloud(self):
        pts = []
        for o in self.obs:
            for k in range(12):
                a = 2 * math.pi * k / 12
                pts.append((o[0] + 0.3 * math.cos(a), o[1] + 0.3 * math.sin(a)))
        pts = np.array(pts)
        d = pts - self.p
        c, s = math.cos(self.h), math.sin(self.h)
        x = d[:, 0] * c + d[:, 1] * s          # 전방
        y = d[:, 0] * s - d[:, 1] * c          # 좌측
        r = np.hypot(x, y)
        keep = (r > self.a.blind_r) & (r < 14.0)
        xyz = np.column_stack([x[keep], y[keep], np.full(keep.sum(), 0.3)]).astype(np.float32)
        m = PointCloud2()
        m.header.frame_id = 'livox_frame'
        m.header.stamp = self.get_clock().now().to_msg()
        m.height, m.width = 1, len(xyz)
        m.fields = [PointField(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate('xyz')]
        m.point_step, m.row_step = 12, 12 * len(xyz)
        m.is_dense = True
        m.data = xyz.tobytes()
        self.pc.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', default='wall', choices=list(SCEN))
    ap.add_argument('--duration', type=float, default=70.0)
    ap.add_argument('--blind_r', type=float, default=2.5)
    ap.add_argument('--goal_n', type=float, default=30.0)
    a = ap.parse_args()
    rclpy.init()
    n = Sim(a)
    try:
        rclpy.spin(n)
    except SystemExit:
        pass
    g = float(np.linalg.norm(n.p - np.array([a.goal_n, 0.0])))
    tr = np.array(n.track)
    print(f'RESULT scenario={a.scenario} min_obstacle_dist={n.min_d:.2f} m '
          f'(부표 반경 0.3 포함 중심거리) final_goal_dist={g:.2f} m '
          f'max|E|={np.abs(tr[:,1]).max():.1f} m pos=({n.p[0]:.1f},{n.p[1]:.1f})')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
