"""vrx_state_bridge — VRX 참값 오도메트리를 KABOAT buoy_avoidance 가 기대하는 상태 토픽으로 바꾼다.

실차에서는 pos_trans(PX4) 와 Simulink 가 내던 것을 VRX 에서 대신 낸다.

  구독  /wamv/sensors/position/ground_truth_odometry   nav_msgs/Odometry (ENU, 월드 원점)
  발행  /usv/state/heading        std_msgs/Float32   NED 선수각 [rad], 북 0, 시계방향 +
        /usv/state/position_ned   geometry_msgs/Point  x = 북, y = 동 [m] (월드 원점)
        /usv/state/goal_ned       geometry_msgs/Point  goal_east/goal_north 파라미터를 NED 로 (1 Hz)
        /fmu/out/operation_mode   px4_msgs/OperationMode  operation_mode 파라미터 (5 Hz)

ENU → NED:  N = y_enu,  E = x_enu,  psi_ned = pi/2 - yaw_enu
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from std_msgs.msg import Float32
from px4_msgs.msg import OperationMode


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class VrxStateBridge(Node):
    def __init__(self):
        super().__init__('vrx_state_bridge')
        self.declare_parameter('odom_topic', '/wamv/sensors/position/ground_truth_odometry')
        self.declare_parameter('goal_east', 0.0)       # 해양누리 WP1 (동 0, 북 10)
        self.declare_parameter('goal_north', 10.0)
        self.declare_parameter('operation_mode', 5)
        # Simulink 연동 시에는 goal_ned 와 operation_mode 를 Simulink 가 낸다 → 둘 다 false
        self.declare_parameter('publish_goal', True)
        self.declare_parameter('publish_mode', True)
        odom_topic = self.get_parameter('odom_topic').value

        # buoy_avoidance 의 상태 구독과 같은 best-effort QoS
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_hdg = self.create_publisher(Float32, '/usv/state/heading', qos)
        self.pub_pos = self.create_publisher(Point, '/usv/state/position_ned', qos)
        self.pub_goal = self.create_publisher(Point, '/usv/state/goal_ned', qos)
        self.pub_mode = self.create_publisher(OperationMode, '/fmu/out/operation_mode', qos)
        self.create_subscription(Odometry, odom_topic, self._cb_odom, 10)
        if self.get_parameter('publish_goal').value:
            self.create_timer(1.0, self._pub_goal)
        if self.get_parameter('publish_mode').value:
            self.create_timer(0.2, self._pub_mode)
        self.get_logger().info(f'odom={odom_topic} goal_enu=({self.get_parameter("goal_east").value}, {self.get_parameter("goal_north").value}) '
                               f'operation_mode={self.get_parameter("operation_mode").value}')

    def _cb_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw_enu = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        self.pub_hdg.publish(Float32(data=float(wrap(math.pi / 2 - yaw_enu))))
        self.pub_pos.publish(Point(x=float(p.y), y=float(p.x), z=0.0))

    def _pub_goal(self):
        e = float(self.get_parameter('goal_east').value)
        nth = float(self.get_parameter('goal_north').value)
        self.pub_goal.publish(Point(x=nth, y=e, z=0.0))

    def _pub_mode(self):
        m = OperationMode()
        m.timestamp = 0
        m.operation_mode = float(self.get_parameter('operation_mode').value)
        self.pub_mode.publish(m)


def main():
    rclpy.init()
    n = VrxStateBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
