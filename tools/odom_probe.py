"""odom_probe.py OUT_PREFIX [초] — 오도메트리 점프·끊김이 Gazebo(원천)인지 ros_gz 브리지인지 가른다 (2026-11-26)

같은 벽시계로 세 줄을 기록한다
  OUT_gz.csv    gz topic -e -t /model/wamv/odometry  (Gazebo 쪽, 브리지 전)   : wall, stamp, x, y
  OUT_ros.csv   /wamv/sensors/position/ground_truth_odometry (ROS 쪽, 브리지 후): wall, stamp, x, y
  OUT_clock.csv /clock                                                        : wall, sim
"""
import re
import subprocess
import sys
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

pre, dur = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 150.0
f_gz = open(pre + '_gz.csv', 'w'); f_gz.write('wall,stamp,x,y\n')
f_ros = open(pre + '_ros.csv', 'w'); f_ros.write('wall,stamp,x,y\n')
f_clk = open(pre + '_clock.csv', 'w'); f_clk.write('wall,sim\n')
T0 = time.time()


def gz_reader():
    """gz topic -e 텍스트 출력에서 header stamp 와 pose position 만 뽑는다."""
    p = subprocess.Popen(['gz', 'topic', '-e', '-t', '/model/wamv/odometry'],
                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
    sec = nsec = None; x = None; in_stamp = in_pos = False
    for line in p.stdout:
        if time.time() - T0 > dur:
            p.kill(); break
        s = line.strip()
        if s.startswith('stamp {'):
            in_stamp = True; sec = nsec = 0; continue
        if in_stamp:
            m = re.match(r'(sec|nsec): (\d+)', s)
            if m:
                if m.group(1) == 'sec': sec = int(m.group(2))
                else: nsec = int(m.group(2))
            elif s == '}':
                in_stamp = False
            continue
        if s.startswith('position {'):
            in_pos = True; x = None; continue
        if in_pos:
            m = re.match(r'(x|y): (-?[\d.e+-]+)', s)
            if m and m.group(1) == 'x':
                x = float(m.group(2))
            elif m and m.group(1) == 'y':
                f_gz.write(f'{time.time() - T0:.3f},{sec + nsec * 1e-9:.3f},{x:.3f},{float(m.group(2)):.3f}\n')
                in_pos = False
            elif s == '}':
                in_pos = False


class Probe(Node):
    def __init__(self):
        super().__init__('odom_probe')
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.cb, 50)
        self.create_subscription(Clock, '/clock', self.cb_clk, qos_profile_sensor_data)
        self.n = 0

    def cb(self, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose.position
        f_ros.write(f'{time.time() - T0:.3f},{st:.3f},{p.x:.3f},{p.y:.3f}\n')

    def cb_clk(self, m):
        self.n += 1
        if self.n % 10 == 0:                      # /clock 은 매우 잦다 — 10 개에 1 개만
            f_clk.write(f'{time.time() - T0:.3f},{m.clock.sec + m.clock.nanosec * 1e-9:.3f}\n')


th = threading.Thread(target=gz_reader, daemon=True); th.start()
rclpy.init(); n = Probe()
while time.time() - T0 < dur:
    rclpy.spin_once(n, timeout_sec=0.05)
for f in (f_gz, f_ros, f_clk):
    f.close()
print('done')
