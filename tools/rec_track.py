"""rec_track.py OUT.csv — ground truth 오도메트리와 부표 ROI 점 수를 10 Hz 로 CSV 에 적는다."""
import math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
STEADY = Clock(clock_type=ClockType.STEADY_TIME)   # WSL 시계가 30 s마다 −2.4 s 되돌려져도 멈추지 않게 (2026-11-26)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

out = open(sys.argv[1], 'w')
out.write('t,E,N,yaw_enu,roll,pitch,n_roi\n')


class Rec(Node):
    def __init__(self):
        super().__init__('rec_track')
        self.odom = None; self.n_roi = -1; self.t0 = time.monotonic()
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.cb, 10)
        self.create_subscription(PointCloud2, '/vrx/points_buoy_roi', self.cb_roi, 5)
        self.create_timer(0.1, self.tick, clock=STEADY)

    def cb(self, m):
        self.odom = m

    def cb_roi(self, m):
        self.n_roi = m.width * m.height

    def tick(self):
        if self.odom is None:
            return
        p = self.odom.pose.pose.position; q = self.odom.pose.pose.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        out.write(f'{time.monotonic() - self.t0:.2f},{p.x:.3f},{p.y:.3f},{yaw:.4f},{roll:.4f},{pitch:.4f},{self.n_roi}\n')
        out.flush()


rclpy.init()
n = Rec()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
