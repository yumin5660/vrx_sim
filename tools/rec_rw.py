"""rec_rw.py PREFIX — rolling window 계획기 시험 기록 (2026-11-26)

PREFIX_ctl.csv  10 Hz : t, E, N, yaw_enu, u(전진), v(횡), r, u_cmd, psi_cmd_enu, oa_flag, T_left, T_right, T_bow
PREFIX_path.csv       : 계획 경로가 바뀔 때마다 (t, k, E, N)   — /rw_planner/path (frame world_enu)
PREFIX_segs.csv       : 마지막 RANSAC 직선 (vrx_rw_front, ENU) / PREFIX_segs_hist.csv : 1 s 마다 나온 직선 전부
PREFIX_grid.npz       : 마지막 점유 격자 + 2 s 마다 쌓은 점유 셀 합집합 (E, N)
"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
STEADY = Clock(clock_type=ClockType.STEADY_TIME)   # WSL 시계가 30 s마다 −2.4 s 되돌려져도 멈추지 않게 (2026-11-26)
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float64, Float32MultiArray, Int32

pre = sys.argv[1]
ctl = open(pre + '_ctl.csv', 'w')
ctl.write('t,E,N,yaw_enu,u,v,r,u_cmd,psi_cmd_enu,oa_flag,T_left,T_right,T_bow,phase\n')   # phase 1 entry 2 maze 3 exit 4 done
pth = open(pre + '_path.csv', 'w')
pth.write('t,k,E,N\n')


class Rec(Node):
    def __init__(self):
        super().__init__('rec_rw')
        self.t0 = time.monotonic(); self.odom = None
        self.cmd = (math.nan, math.nan); self.flag = 0; self.T = [0.0, 0.0, 0.0]
        self.last_path = None; self.grid = None; self.occ = set()
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.cb_odom, 10)
        self.create_subscription(Twist, '/vfh/command', self.cb_cmd, 10)          # ENU (bridge 출력)
        self.create_subscription(Bool, '/vfh/oa_flag', self.cb_flag, 10)
        for i, s in enumerate(['left', 'right', 'bow']):
            self.create_subscription(Float64, f'/wamv/thrusters/{s}/thrust',
                                     lambda m, i=i: self.T.__setitem__(i, m.data), 10)
        self.create_subscription(Path, '/rw_planner/path', self.cb_path, 5)
        self.create_subscription(OccupancyGrid, '/rw_planner/grid', self.cb_grid, 1)
        self.segs = []
        self.phase = 0
        self.create_subscription(Int32, '/rw_front/phase', lambda m: setattr(self, 'phase', m.data), 10)
        self.seg_hist = open(pre + '_segs_hist.csv', 'w')
        self.seg_hist.write('t,e0,n0,e1,n1\n')
        self.create_subscription(Float32MultiArray, '/rw_front/segments', self.cb_segs, 1)
        self.create_timer(0.1, self.tick, clock=STEADY)
        self.create_timer(2.0, self.snap, clock=STEADY)

    def t(self): return time.monotonic() - self.t0
    def cb_odom(self, m): self.odom = m
    def cb_cmd(self, m): self.cmd = (m.linear.x, m.angular.z)
    def cb_flag(self, m): self.flag = int(m.data)

    def cb_path(self, m):
        xy = np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses])
        if len(xy) == 0: return
        if self.last_path is not None and len(self.last_path) == len(xy) and np.allclose(self.last_path, xy, atol=0.05):
            return
        self.last_path = xy; t = self.t()
        for k, (e, n) in enumerate(xy):
            pth.write(f'{t:.2f},{k},{e:.2f},{n:.2f}\n')
        pth.flush()

    def cb_grid(self, m): self.grid = m

    def cb_segs(self, m):
        self.segs = list(m.data); t = self.t()
        for i in range(0, len(self.segs) - 3, 4):
            self.seg_hist.write(f'{t:.2f},' + ','.join(f'{v:.2f}' for v in self.segs[i:i + 4]) + '\n')
        self.seg_hist.flush()

    def snap(self):
        g = self.grid
        if g is None: return
        a = np.array(g.data, dtype=np.int16).reshape(g.info.height, g.info.width)
        iy, ix = np.nonzero(a == 100)
        r = g.info.resolution; ox, oy = g.info.origin.position.x, g.info.origin.position.y
        for x, y in zip(ox + (ix + .5) * r, oy + (iy + .5) * r):
            self.occ.add((round(x * 4) / 4, round(y * 4) / 4))

    def tick(self):
        if self.odom is None: return
        p = self.odom.pose.pose.position; q = self.odom.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        tw = self.odom.twist.twist
        ctl.write(f'{self.t():.2f},{p.x:.3f},{p.y:.3f},{yaw:.4f},{tw.linear.x:.3f},{tw.linear.y:.3f},{tw.angular.z:.4f},'
                  f'{self.cmd[0]:.3f},{self.cmd[1]:.4f},{self.flag},{self.T[0]:.1f},{self.T[1]:.1f},{self.T[2]:.1f},{self.phase}\n')
        ctl.flush()

    def save(self):
        np.savetxt(pre + '_segs.csv', np.array(self.segs).reshape(-1, 4) if self.segs else np.zeros((0, 4)), delimiter=',', header='e0,n0,e1,n1', comments='', fmt='%.2f')
        g = self.grid; occ = np.array(sorted(self.occ)) if self.occ else np.zeros((0, 2))
        if g is not None:
            a = np.array(g.data, dtype=np.int16).reshape(g.info.height, g.info.width)
            np.savez(pre + '_grid.npz', grid=a, res=g.info.resolution,
                     ox=g.info.origin.position.x, oy=g.info.origin.position.y, occ=occ)
        else:
            np.savez(pre + '_grid.npz', occ=occ)


rclpy.init(); n = Rec()
try:
    rclpy.spin(n)
except (KeyboardInterrupt, Exception):
    pass
finally:
    n.save(); ctl.close(); pth.close()
