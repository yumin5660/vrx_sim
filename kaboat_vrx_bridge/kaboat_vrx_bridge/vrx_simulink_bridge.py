"""vrx_simulink_bridge — Simulink(9주차 W09_1_vrx.slx 와 같은 통신 구조) ↔ KABOAT 원본 노드.

W09_1_vrx.slx 가 실제로 쓰는 토픽 (2026-11-22 모델에서 직접 확인, 전부 Reliable)
  발행  /usv/state/goal_enu            geometry_msgs/Point   x = 동, y = 북 (월드 ENU)
        /wamv/thrusters/{left,right,bow}/thrust  std_msgs/Float64
  구독  /vfh/command                   geometry_msgs/Twist   linear.x = 속력, angular.z = **절대 ENU 방위** [rad]
                                                             (모델 안 AvoidSeam/EnuToNed 가 NED 로 바꿈)
        /vfh/oa_flag                   std_msgs/Bool         true 일 때만 /vfh/command 를 씀 (나이 < oa_timeout)
        /wamv/sensors/position/ground_truth_odometry

KABOAT 원본 노드의 약속은 이와 다르다 → 여기서 맞춘다
  원본 출력  /vfh/command 의 angular.z = **절대 NED** 선수각
      → 런치에서 원본 출력을 /kaboat/vfh/{command,oa_flag} 로 리매핑하고
        여기서 ψ_ENU = π/2 − ψ_NED 로 바꿔 /vfh/command 로 다시 낸다 (oa_flag 는 그대로)
  원본 입력  /usv/state/goal_ned (x = 북, y = 동)
      → /usv/state/goal_enu 를 받아 바꿔 낸다
  원본 입력  /fmu/out/operation_mode (px4_msgs) — W09 모델에는 모드가 없다
      → /usv/cmd/operation_mode (std_msgs/Int32) 를 받으면 그 값, 받기 전에는 파라미터 default_mode
        (W09 모델 그대로면 default_mode 하나로 돈다. 텀프로젝트 Stateflow 는 Int32 하나만 더 내면 됨)
  도킹       /usv/cmd/docking_detect (std_msgs/Bool) → /fmu/out/for_docking_mission
             /fmu/in/docking_test_param → /usv/docking/target (std_msgs/Float64MultiArray, **월드 ENU**)
               [valid, idx_E, idx_N, wp_E, wp_N, approach_psi_enu]
               idx = 고른 베이 안쪽 벽 중앙, wp = 입구 앞 접근점, approach_psi = wp→idx 방위 (ENU, 동 0, 반시계 +)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import Bool, Float32, Float64MultiArray, Int32
from px4_msgs.msg import DockingTestParam, ForDockingMission, OperationMode


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class VrxSimulinkBridge(Node):
    def __init__(self):
        super().__init__('vrx_simulink_bridge')
        self.declare_parameter('lidar_forward_m', 0.7)   # base_link → 라이다 전방 거리
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('default_mode', 3)        # /usv/cmd/operation_mode 를 받기 전 모드 (−1 = 없음)
        self.lidar_fwd = float(self.get_parameter('lidar_forward_m').value)
        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)

        # → 원본 노드
        self.pub_mode = self.create_publisher(OperationMode, '/fmu/out/operation_mode', be)
        self.pub_dock_in = self.create_publisher(ForDockingMission, '/fmu/out/for_docking_mission', be)
        self.pub_goal_ned = self.create_publisher(Point, '/usv/state/goal_ned', be)
        # → Simulink (W09 모델과 같은 Reliable)
        self.pub_cmd = self.create_publisher(Twist, '/vfh/command', 10)
        self.pub_flag = self.create_publisher(Bool, '/vfh/oa_flag', 10)
        self.pub_target = self.create_publisher(Float64MultiArray, '/usv/docking/target', 10)
        self.pub_target_body = self.create_publisher(Float64MultiArray, '/usv/docking/target_body', 10)

        # ← Simulink
        self.create_subscription(Point, '/usv/state/goal_enu', self._cb_goal_enu, 10)
        self.create_subscription(Int32, '/usv/cmd/operation_mode', self._cb_mode, 10)
        self.create_subscription(Bool, '/usv/cmd/docking_detect', self._cb_detect, 10)
        # ← 원본 노드 (런치에서 리매핑한 출력)
        self.create_subscription(Twist, '/kaboat/vfh/command', self._cb_cmd, 10)
        self.create_subscription(Bool, '/kaboat/vfh/oa_flag', self._cb_flag, 10)
        self.create_subscription(DockingTestParam, '/fmu/in/docking_test_param', self._cb_dock, 10)
        # ← 상태 (vrx_state_bridge)
        self.create_subscription(Point, '/usv/state/position_ned', self._cb_pos, be)
        self.create_subscription(Float32, '/usv/state/heading', self._cb_hdg, be)

        dm = int(self.get_parameter('default_mode').value)
        self.mode = dm if dm >= 0 else None
        self.mode_from_simulink = False
        self.detect = False
        self.pos = None
        self.hdg = None
        self.world = None
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._republish)
        self.get_logger().info(
            f'W09 통신 구조로 연결: /usv/state/goal_enu → goal_ned, /kaboat/vfh/command(NED) → /vfh/command(ENU). '
            f'모드: /usv/cmd/operation_mode 받기 전까지 {self.mode}')

    # ── Simulink → 원본 ─────────────────────────────────────────────
    def _cb_goal_enu(self, msg):
        self.pub_goal_ned.publish(Point(x=msg.y, y=msg.x, z=0.0))

    def _cb_mode(self, msg):
        if msg.data != self.mode or not self.mode_from_simulink:
            self.get_logger().info(f'operation_mode {self.mode} → {msg.data} (Simulink)')
        self.mode = int(msg.data)
        self.mode_from_simulink = True

    def _cb_detect(self, msg):
        if bool(msg.data) != self.detect:
            self.get_logger().info(f'docking detect_on {int(self.detect)} → {int(msg.data)}')
            if msg.data:
                self.world = None
        self.detect = bool(msg.data)

    def _republish(self):
        if self.mode is not None:
            m = OperationMode()
            m.timestamp = self.get_clock().now().nanoseconds // 1000
            m.operation_mode = float(self.mode)
            self.pub_mode.publish(m)
        d = ForDockingMission()
        d.timestamp = self.get_clock().now().nanoseconds // 1000
        d.detect_on = 1.0 if self.detect else 0.0
        self.pub_dock_in.publish(d)

    # ── 원본 → Simulink ─────────────────────────────────────────────
    def _cb_cmd(self, msg):
        out = Twist()
        out.linear.x = msg.linear.x
        out.angular.z = wrap(math.pi / 2.0 - msg.angular.z)      # 절대 NED 선수각 → 절대 ENU 방위
        self.pub_cmd.publish(out)

    def _cb_flag(self, msg):
        self.pub_flag.publish(msg)

    def _cb_pos(self, msg):
        self.pos = (msg.x, msg.y)

    def _cb_hdg(self, msg):
        self.hdg = float(msg.data)

    def _to_world_ned(self, x_fwd, y_right):
        """잠금 순간 라이다 기준 (x 전방, y 우현) → 월드 NED."""
        n0, e0 = self.pos
        c, s = math.cos(self.hdg), math.sin(self.hdg)
        xf = x_fwd + self.lidar_fwd
        return n0 + c * xf - s * y_right, e0 + s * xf + c * y_right

    def _cb_dock(self, msg):
        valid = msg.psi_ned == 1.0          # 원본 계약: psi_ned==1.0 이 detect_valid 플래그
        self.pub_target_body.publish(Float64MultiArray(
            data=[float(valid), msg.idx_ned_x, msg.idx_ned_y, msg.wp_ned_x, msg.wp_ned_y]))
        if not valid:
            self.world = None
        elif self.world is None and self.pos is not None and self.hdg is not None:
            iN, iE = self._to_world_ned(msg.idx_ned_x, msg.idx_ned_y)
            wN, wE = self._to_world_ned(msg.wp_ned_x, msg.wp_ned_y)
            psi_enu = math.atan2(iN - wN, iE - wE)
            self.world = [1.0, iE, iN, wE, wN, psi_enu]
            self.get_logger().info(
                f'도킹 목표 잠금 (월드 ENU): idx=(동 {iE:.2f}, 북 {iN:.2f}) wp=(동 {wE:.2f}, 북 {wN:.2f}) '
                f'진입 방위(ENU)={math.degrees(psi_enu):.1f}°')
        out = self.world if self.world is not None else [0.0] * 6
        self.pub_target.publish(Float64MultiArray(data=out))


def main():
    rclpy.init()
    n = VrxSimulinkBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
