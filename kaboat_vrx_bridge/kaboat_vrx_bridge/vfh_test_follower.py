"""vfh_test_follower — /vfh/command 를 좌·우 추력으로 바꾸는 **시험용** 간이 제어기.

실차·텀프로젝트에서는 Simulink(헤딩 P-D + 속도 PI + 추력배분)가 이 자리에 온다.
여기서는 VRX 에서 부표 회피의 폐루프를 눈으로 확인하려고 최소한만 둔다. 튜닝 대상 아님.

  구독  /vfh/command       geometry_msgs/Twist  linear.x = 속력 [m/s], angular.z = 절대 NED 선수각 [rad]
        ground truth 오도메트리 (ENU)
  발행  /wamv/thrusters/{left,right}/thrust  std_msgs/Float64 [N]

명령이 cmd_timeout_sec 넘게 끊기면 추력 0.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class VfhTestFollower(Node):
    def __init__(self):
        super().__init__('vfh_test_follower')
        dp = self.declare_parameter
        dp('odom_topic', '/wamv/sensors/position/ground_truth_odometry')
        dp('k_ff', 120.0)        # 속력 피드포워드 [N per m/s]
        dp('kp_u', 250.0)        # 속력 오차 [N per m/s]
        dp('kp_psi', 220.0)      # 선수각 오차 [N per rad]
        dp('kd_r', 180.0)        # 선회율 감쇠 [N per rad/s]
        dp('max_common', 300.0)
        dp('max_diff', 200.0)
        dp('cmd_timeout_sec', 0.5)
        self.P = {k: self.get_parameter(k).value for k in
                  ['k_ff', 'kp_u', 'kp_psi', 'kd_r', 'max_common', 'max_diff', 'cmd_timeout_sec']}
        self.pub_l = self.create_publisher(Float64, '/wamv/thrusters/left/thrust', 10)
        self.pub_r = self.create_publisher(Float64, '/wamv/thrusters/right/thrust', 10)
        self.create_subscription(Twist, '/vfh/command', self._cb_cmd, 10)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self._cb_odom, 10)
        self.create_timer(0.05, self._loop)
        self.cmd = None
        self.t_cmd = None
        self.psi = None      # ENU yaw
        self.r = 0.0
        self.u = 0.0
        self._prev = None    # (t, x, y, psi)
        self.get_logger().info('시험용 추종기 — Simulink 대신 좌·우 추력을 낸다')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _cb_cmd(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.t_cmd = self._now()

    def _cb_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        psi = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._prev is not None:
            dt = t - self._prev[0]
            if dt > 1e-3:
                vx = (p.x - self._prev[1]) / dt
                vy = (p.y - self._prev[2]) / dt
                u = vx * math.cos(psi) + vy * math.sin(psi)
                r = wrap(psi - self._prev[3]) / dt
                self.u = 0.7 * self.u + 0.3 * u
                self.r = 0.7 * self.r + 0.3 * r
        self._prev = (t, p.x, p.y, psi)
        self.psi = psi

    def _send(self, left, right):
        self.pub_l.publish(Float64(data=float(left)))
        self.pub_r.publish(Float64(data=float(right)))

    def _loop(self):
        P = self.P
        if self.cmd is None or self.psi is None or self._now() - self.t_cmd > P['cmd_timeout_sec']:
            self._send(0.0, 0.0)
            return
        u_cmd, yaw_ned = self.cmd
        psi_cmd = wrap(math.pi / 2 - yaw_ned)          # NED → ENU
        e = wrap(psi_cmd - self.psi)
        common = P['k_ff'] * u_cmd + P['kp_u'] * (u_cmd - self.u)
        common = max(-P['max_common'] * 0.3, min(P['max_common'], common))
        if u_cmd <= 1e-3:
            common = 0.0
        diff = P['kp_psi'] * e - P['kd_r'] * self.r      # ENU 반시계 + → 우현 추진기를 더 밂
        diff = max(-P['max_diff'], min(P['max_diff'], diff))
        self._send(common - diff, common + diff)


def main():
    rclpy.init()
    n = VfhTestFollower()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n._send(0.0, 0.0)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
