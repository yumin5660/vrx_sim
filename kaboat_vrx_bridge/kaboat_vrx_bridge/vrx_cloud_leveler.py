"""vrx_cloud_leveler — 라이다 점군을 배의 롤·피치만큼 되돌려 '수면 기준 높이'로 바꾼다.

까닭 (2026-11-22 실측)
  VRX 배는 파도에 3° 안팎으로 기운다. 라이다가 기울면 10 m 앞 수면이 0.5 m 높아 보여서
  배 둘레에 지름 12~21 m 짜리 '수면 고리' 클러스터가 생긴다 (라이다 기준 z -1.85 ~ -1.31).
  해양누리의 부유 차단벽 본체는 수면 위 0.5 m 뿐이라 높이 문턱만으로는 둘을 못 가른다.

하는 일
  p_lidar → (롤·피치만) 회전 → + 라이다 장착 높이 + 선체 상하동요(odom z)
  출력 점:  x 전방(수평), y 좌현(수평), z = 평균 수면 위 높이 [m]
  선수각(요)은 돌리지 않는다 — 원본 노드들이 기대하는 '배 기준' 좌표를 유지한다.

  구독  /wamv/sensors/lidars/lidar_wamv_sensor/points, ground truth 오도메트리
  발행  /vrx/points_level  (sensor_msgs/PointCloud2, x/y/z float32, frame_id 는 입력 그대로)
        /vrx/points_buoy_roi  (roi_topic 을 줄 때만) — 자세 적응 ROI (2026-11-25)
              '자세 보정 높이'가 roi_z_min ~ roi_z_max 인 점만 남기되 **좌표는 라이다 원래 값 그대로** 낸다.
              자세 보정 높이 = (롤·피치로 편 점의 z − 라이다 장착 높이) + (지금 상하동요 − 평균 상하동요)
              → 배가 수평이고 평균 높이에 있으면 라이다 원래 z 와 같다. 그래서 문턱은 buoy_params_vrx.yaml 의
                고정 z 띠(-1.2 ~ 0.0)를 그대로 쓴다. (수면 위 절대 높이로 잡았다가 월드 z=0 이 수면이 아니어서
                띠가 부표 위로 0.5 m 떠 버린 적 있음 — 2026-11-25 1차 시험)
              부표 노드는 라이다 점을 카메라에 투영해 색을 읽는데, 외재값이 라이다 원래 좌표 기준이라
              수평화한 점군을 주면 15 m 앞에서 투영이 ~20 px 어긋난다. 그래서 '거르는 기준'만 수평화하고
              점 자체는 돌리지 않는다. 고정 z 띠(라이다 기준 -1.2 ~ 0.0)는 배가 3° 기울면 15 m 앞에서
              ±0.8 m 움직여 게이트 부표가 ROI 에 들락날락했다 (RViz 관찰).
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField


def quat_to_rp_matrix(q):
    """쿼터니언의 롤·피치만 쓴 회전행렬 (요 제거)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    # R = Ry(pitch) @ Rx(roll)
    return np.array([[cp, sp * sr, sp * cr],
                     [0.0, cr, -sr],
                     [-sp, cp * sr, cp * cr]]), roll, pitch


class CloudLeveler(Node):
    def __init__(self):
        super().__init__('vrx_cloud_leveler')
        dp = self.declare_parameter
        dp('in_topic', '/wamv/sensors/lidars/lidar_wamv_sensor/points')
        dp('out_topic', '/vrx/points_level')
        dp('odom_topic', '/wamv/sensors/position/ground_truth_odometry')
        dp('lidar_offset', [0.7, 0.0, 1.9])     # base_link 기준 라이다 위치 (wamv_term_components.xacro)
        dp('roi_topic', '')                     # '' 이면 ROI 점군을 내지 않음
        dp('roi_z_min', -1.2)                   # 자세 보정 높이 [m] (라이다 기준) — buoy_params_vrx z_min_m 과 같게
        dp('roi_z_max', 0.0)                    #                                     z_max_m
        dp('heave_tau', 10.0)                   # 평균 상하동요 저역통과 시상수 [s]
        g = lambda k: self.get_parameter(k).value
        self.off = np.array(g('lidar_offset'), dtype=np.float64)
        self.R = np.eye(3)
        self.heave = 0.0
        self.have_odom = False
        self.pub = self.create_publisher(PointCloud2, g('out_topic'), 5)
        self.roi_z = (float(g('roi_z_min')), float(g('roi_z_max')))
        self.heave_tau = float(g('heave_tau'))
        self.heave_mean = None
        self.t_heave = None
        self.pub_roi = self.create_publisher(PointCloud2, g('roi_topic'), 5) if g('roi_topic') else None
        self.create_subscription(Odometry, g('odom_topic'), self._cb_odom, 20)
        self.create_subscription(PointCloud2, g('in_topic'), self._cb_cloud, 5)
        self._fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate('xyz')]
        self.get_logger().info(f"{g('in_topic')} → {g('out_topic')} (z = 수면 위 높이)")

    def _cb_odom(self, msg):
        self.R, _, _ = quat_to_rp_matrix(msg.pose.pose.orientation)
        self.heave = float(msg.pose.pose.position.z)
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.heave_mean is None:
            self.heave_mean = self.heave
        elif self.t_heave is not None and t > self.t_heave:
            a = min(1.0, (t - self.t_heave) / self.heave_tau)
            self.heave_mean += a * (self.heave - self.heave_mean)
        self.t_heave = t
        self.have_odom = True

    def _cb_cloud(self, msg):
        if not self.have_odom:
            return
        f = {x.name: x.offset for x in msg.fields}
        n = msg.width * msg.height
        if n == 0:
            return
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
        xyz = np.empty((n, 3), np.float32)
        for i, k in enumerate('xyz'):
            xyz[:, i] = raw[:, f[k]:f[k] + 4].copy().view(np.float32).ravel()
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        # 배 기준점(base_link) 에서 본 위치를 수평으로 편 뒤, 라이다 수평 위치를 다시 뺀다
        p = (self.R @ (xyz.astype(np.float64) + self.off).T).T
        lev_off = self.R @ self.off
        out = np.empty_like(p)
        out[:, 0] = p[:, 0] - lev_off[0]
        out[:, 1] = p[:, 1] - lev_off[1]
        out[:, 2] = p[:, 2] + self.heave          # 평균 수면(월드 z=0) 위 높이
        out = out.astype(np.float32)
        self.pub.publish(self._cloud(msg.header, out))

        if self.pub_roi is not None:
            z_att = p[:, 2] - self.off[2] + (self.heave - self.heave_mean)   # 자세 보정 높이 (라이다 기준)
            keep = (z_att > self.roi_z[0]) & (z_att < self.roi_z[1])
            self.pub_roi.publish(self._cloud(msg.header, xyz[keep]))   # 좌표는 라이다 원래 값

    def _cloud(self, header, pts):
        m = PointCloud2()
        m.header = header
        m.height, m.width = 1, len(pts)
        m.fields = self._fields
        m.is_bigendian = False
        m.point_step, m.row_step = 12, 12 * len(pts)
        m.is_dense = True
        m.data = np.ascontiguousarray(pts, dtype=np.float32).tobytes()
        return m


def main():
    rclpy.init()
    n = CloudLeveler()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
