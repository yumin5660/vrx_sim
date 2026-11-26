#!/usr/bin/env python3
"""
docking_shape_detector — 도킹 모드에서 카메라로 베이 표식 순서 인식 (2026-11-05)
────────────────────────────────────────────────────────────────────────
⚠️ 현재는 '인식 흉내' 단계: 결과를 발행만 하고 도킹 제어(라이다 검출기의
   bay.target_idx, /fmu/in/docking_test_param)에는 연결하지 않는다.

입력
  /image_raw                 sensor_msgs/Image (컬러. ⚠️ /image_raw/compressed 는 mono8 이라 못 씀)
  /fmu/out/operation_mode    active_mode(4) 일 때만 처리, 벗어나면 투표 초기화
출력 (화면 왼쪽→오른쪽 번호)
  /docking/shape_order       std_msgs/String       "0:red_square,1:blue_triangle,2:yellow_circle"
  /docking/shape_indices     std_msgs/Int32MultiArray  [red_square, blue_triangle, yellow_circle] 각각의 번호
                                                     (못 본 도형은 -1)
  /docking/target_bay_idx    std_msgs/Int32        target_shape 의 번호 (모르면 -1)
  /docking/shape_overlay/compressed  디버그 영상 (overlay.enable)
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String, Int32, Int32MultiArray
from px4_msgs.msg import OperationMode
from cv_bridge import CvBridge

from ugv_docking_pkg.shape_core import SHAPES, DEFAULT_PARAMS, detect_shapes, ShapeVoter, draw_overlay


class DockingShapeDetector(Node):
    def __init__(self):
        super().__init__('docking_shape_detector')
        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('active_mode', 4)
        self.declare_parameter('target_shape', 'red_square')   # red_square / blue_triangle / yellow_circle
        self.declare_parameter('process_hz', 5.0)
        self.declare_parameter('vote_window', 15)
        self.declare_parameter('vote_min_hits', 8)
        self.declare_parameter('overlay.enable', True)
        for k in ('min_area_px', 'max_area_frac', 'roi_bottom_frac', 'circle_min_circularity'):
            self.declare_parameter(k, float(DEFAULT_PARAMS[k]))

        g = lambda n: self.get_parameter(n).value
        self.active_mode = int(g('active_mode'))
        self.target_shape = str(g('target_shape'))
        if self.target_shape not in SHAPES:
            self.get_logger().warn(f"target_shape '{self.target_shape}' 이 {SHAPES} 에 없음 → target_bay_idx 는 항상 -1")
        self.period = 1.0 / float(g('process_hz'))
        self.overlay = bool(g('overlay.enable'))
        self.p = dict(DEFAULT_PARAMS)
        for k in ('min_area_px', 'max_area_frac', 'roi_bottom_frac', 'circle_min_circularity'):
            self.p[k] = float(g(k))
        self.voter = ShapeVoter(int(g('vote_window')), int(g('vote_min_hits')))
        self.bridge = CvBridge()

        self.active = False
        self.last_t = 0.0
        self.last_order = None

        self.create_subscription(Image, g('image_topic'), self.image_cb, qos_profile_sensor_data)
        self.create_subscription(OperationMode, '/fmu/out/operation_mode', self.mode_cb, qos_profile_sensor_data)
        self.pub_order = self.create_publisher(String, '/docking/shape_order', 10)
        self.pub_idx = self.create_publisher(Int32MultiArray, '/docking/shape_indices', 10)
        self.pub_target = self.create_publisher(Int32, '/docking/target_bay_idx', 10)
        self.pub_ov = self.create_publisher(CompressedImage, '/docking/shape_overlay/compressed', 2)
        self.get_logger().info(f"도형 검출 대기 (mode {self.active_mode}, target={self.target_shape})")

    def mode_cb(self, m):
        active = round(float(m.operation_mode)) == self.active_mode
        if active != self.active:
            self.get_logger().info('도킹 모드 진입: 도형 인식 시작' if active else '도킹 모드 해제: 투표 초기화')
            self.voter.reset()
            self.last_order = None
        self.active = active

    def image_cb(self, msg):
        if not self.active:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_t < self.period:
            return
        self.last_t = now
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'이미지 변환 실패: {e}', throttle_duration_sec=5.0)
            return

        dets = detect_shapes(bgr, self.p)
        res = self.voter.update(dets)

        idx = res['index']
        self.pub_order.publish(String(data=','.join(f'{i}:{s}' for i, s in enumerate(res['order']))))
        self.pub_idx.publish(Int32MultiArray(data=[int(idx.get(s, -1)) for s in SHAPES]))
        self.pub_target.publish(Int32(data=int(idx.get(self.target_shape, -1))))

        if res['order'] != self.last_order:
            tag = '확정' if res['complete'] else '부분'
            self.get_logger().info(f"도형 순서({tag}, 좌→우): {res['order']}  → {self.target_shape} = "
                                   f"{idx.get(self.target_shape, -1)}")
            self.last_order = list(res['order'])

        if self.overlay:
            ok, buf = cv2.imencode('.jpg', draw_overlay(bgr, dets, res), [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                out = CompressedImage(format='jpeg', data=buf.tobytes())
                out.header = msg.header
                self.pub_ov.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DockingShapeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
