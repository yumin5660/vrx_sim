"""roi_probe.py OUT.csv — 스캔마다 15 m 안 게이트 부표 각각에 대해, 같은 스캔에서
고정 z 띠(라이다 기준 -1.2 ~ 0.0)와 자세 적응 띠(수면 위 0.95 ~ 1.95)에 든 점 수를 센다.
점 → 월드는 오도메트리의 전체 자세(롤·피치·요)로 바꿔 부표 중심과 수평거리 1.0 m 이내를 '그 부표 점'으로 본다."""
import math, sys
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

GATES = [(-26.0, 4.5, 0.0), (-20.5, 4.0, 2.6), (-15.0, 4.0, 2.6), (-9.5, 4.0, 0.0), (-4.0, 4.0, -2.6), (1.5, 4.5, -2.6)]
BUOYS = []
for i, (gy, hw, cx) in enumerate(GATES, 1):
    BUOYS += [(f'g{i}R', cx + hw, gy), (f'g{i}G', cx - hw, gy)]
OFF = np.array([0.7, 0.0, 1.9])          # base_link → 라이다
out = open(sys.argv[1], 'w')
out.write('t,boatN,buoy,range,n_fixed,n_adapt,roll,pitch\n')


def quat_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Probe(Node):
    def __init__(self):
        super().__init__('roi_probe')
        self.od = None; self.t0 = None
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', lambda m: setattr(self, 'od', m), 20)
        self.create_subscription(PointCloud2, '/wamv/sensors/lidars/lidar_wamv_sensor/points', self.cb, 5)

    def cb(self, msg):
        if self.od is None:
            return
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.t0 = self.t0 or t
        f = {x.name: x.offset for x in msg.fields}; n = msg.width * msg.height
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
        p = np.stack([raw[:, f[k]:f[k] + 4].copy().view(np.float32).ravel() for k in 'xyz'], 1).astype(float)
        p = p[np.isfinite(p).all(1)]
        q = self.od.pose.pose.orientation; pos = self.od.pose.pose.position
        R = quat_R(q)
        w = (R @ (p + OFF).T).T + np.array([pos.x, pos.y, pos.z])     # 월드 ENU (z = 수면 위)
        roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
        pitch = math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))))
        fixed = (p[:, 2] > -1.2) & (p[:, 2] < 0.0)
        # leveler v2 와 같은 식: 롤·피치만 편 z − 장착높이 + (상하동요 − 평균)
        cr, sr = math.cos(math.radians(roll)), math.sin(math.radians(roll))
        cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
        Rrp = np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])
        z_lv = (Rrp @ (p + OFF).T).T[:, 2] - OFF[2]
        self.hm = pos.z if getattr(self, 'hm', None) is None else self.hm + 0.01 * (pos.z - self.hm)
        z_att = z_lv + (pos.z - self.hm)
        adapt = (z_att > -1.2) & (z_att < 0.0)
        for name, bx, by in BUOYS:
            rng = math.hypot(bx - pos.x, by - pos.y)
            if rng > 15 or by < pos.y - 1:           # 앞쪽 15 m 안 부표만
                continue
            near = np.hypot(w[:, 0] - bx, w[:, 1] - by) < 1.0
            out.write(f'{t - self.t0:.2f},{pos.y:.2f},{name},{rng:.1f},{int((near & fixed).sum())},'
                      f'{int((near & adapt).sum())},{roll:.2f},{pitch:.2f}\n')
        out.flush()


rclpy.init()
nd = Probe()
try:
    rclpy.spin(nd)
except KeyboardInterrupt:
    pass
