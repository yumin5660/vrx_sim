"""vrx_placard_detector — 도킹 표식(색 × 모양)을 카메라로 읽어 목표 베이 번호를 낸다.

원본 ugv_docking_pkg/docking_shape_detector 는 '빨강 네모 · 파랑 세모 · 노랑 원' 세 조합만 안다.
KABOAT 규정(임무설명 Ⅲ)은 모양 3 × 색 5 의 임의 조합이고, 해양누리 월드는
'파랑 네모(서) · 초록 원(가운데) · 빨강 세모(동)' 이라 원본으로는 못 읽는다. 그래서 VRX 용으로 따로 둔다.
출력 토픽 이름과 뜻은 원본과 같다 → vrx_docking_detector 가 그대로 받는다.

  구독  카메라 영상 (rgb8), /fmu/out/operation_mode (active_mode 일 때만 처리)
  발행  /docking/target_bay_idx   std_msgs/Int32    목표 표식의 왼쪽→오른쪽 번호 (0,1,2). 모르면 -1
        /docking/shape_order      std_msgs/String   "0:blue_square,1:green_circle,2:red_triangle"
        /docking/shape_overlay/compressed           디버그 영상

  목표는 파라미터 target_color / target_shape (예: green / circle).

판정 (교수님 예제 tp_percep 의 HSV 표와 모양 판정을 따름)
  1) 색마다 HSV 마스크 → 덩어리
  2) **표식판(흰 판) 위에 있는 덩어리만** 남김 — 같은 색 부표(초록·빨강 공)를 거르는 장치
  3) 꼭짓점 수 · 채움률로 세모/네모/원
  4) 가로 위치로 정렬 → 최근 N 프레임 투표로 순서 확정
"""
import collections

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Int32, String
from px4_msgs.msg import OperationMode

COLORS = {   # OpenCV HSV (H 0~179) — TP_vrx_lite/tp_percep.py 와 같은 값
    'red': [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'green': [((40, 60, 40), (85, 255, 255))],
    'yellow': [((22, 90, 90), (34, 255, 255))],
    'blue': [((100, 90, 50), (130, 255, 255))],
    'orange': [((11, 120, 120), (21, 255, 255))],
}
DRAW = {'red': (40, 40, 230), 'green': (60, 200, 60), 'yellow': (40, 220, 230),
        'blue': (230, 120, 40), 'orange': (30, 140, 255)}


def image_to_bgr(msg):
    buf = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
    return None


def shape_of(cnt, area):
    peri = cv2.arcLength(cnt, True)
    if peri <= 0:
        return None
    n = len(cv2.approxPolyDP(cnt, 0.04 * peri, True))
    x, y, w, h = cv2.boundingRect(cnt)
    fill = area / float(w * h)
    circ = 4.0 * np.pi * area / (peri * peri)
    if n == 3 or fill < 0.62:
        return 'triangle'
    if n == 4 and fill > 0.80:
        return 'square'
    if circ > 0.70 and fill > 0.65:
        return 'circle'
    return None


class PlacardDetector(Node):
    def __init__(self):
        super().__init__('vrx_placard_detector')
        dp = self.declare_parameter
        dp('image_topic', '/wamv/sensors/cameras/front_camera_sensor/image_raw')
        dp('target_color', 'green')
        dp('target_shape', 'circle')
        dp('active_mode', 4)
        dp('always_on', False)          # true 면 모드와 무관하게 처리 (시험용)
        dp('process_hz', 5.0)
        dp('min_area_px', 40)
        dp('board_s_max', 60)           # 표식판(흰색) 판정: 둘레 띠의 채도 평균 상한
        dp('board_v_min', 150)          #                   명도 평균 하한
        dp('vote_window', 10)
        dp('vote_min_hits', 5)
        g = lambda k: self.get_parameter(k).value
        self.P = {k: g(k) for k in ['target_color', 'target_shape', 'active_mode', 'always_on', 'min_area_px',
                                    'board_s_max', 'board_v_min', 'vote_window', 'vote_min_hits']}
        self.period = 1.0 / float(g('process_hz'))
        self.last_t = 0.0
        self.active = bool(self.P['always_on'])
        self.votes = collections.deque(maxlen=int(self.P['vote_window']))
        self.pub_idx = self.create_publisher(Int32, '/docking/target_bay_idx', 10)
        self.pub_order = self.create_publisher(String, '/docking/shape_order', 10)
        self.pub_ov = self.create_publisher(CompressedImage, '/docking/shape_overlay/compressed', 2)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=2)
        self.create_subscription(Image, g('image_topic'), self._cb_img, qos)
        self.create_subscription(OperationMode, '/fmu/out/operation_mode', self._cb_mode, qos_profile_sensor_data)
        self.target = f"{self.P['target_color']}_{self.P['target_shape']}"
        self.get_logger().info(f'표식 검출 대기 (mode {self.P["active_mode"]}, 목표 {self.target})')

    def _cb_mode(self, m):
        if self.P['always_on']:
            return
        act = round(float(m.operation_mode)) == int(self.P['active_mode'])
        if act != self.active:
            self.get_logger().info('도킹 모드: 표식 인식 시작' if act else '도킹 모드 해제: 투표 초기화')
            self.votes.clear()
        self.active = act

    def _on_board(self, hsv, x, y, w, h):
        H, W = hsv.shape[:2]
        pad = max(3, int(0.35 * max(w, h)))
        x0, y0, x1, y1 = max(0, x - pad), max(0, y - pad), min(W, x + w + pad), min(H, y + h + pad)
        ring = np.ones((y1 - y0, x1 - x0), bool)
        ring[y - y0:y - y0 + h, x - x0:x - x0 + w] = False
        if ring.sum() < 10:
            return False
        roi = hsv[y0:y1, x0:x1][ring]
        return roi[:, 1].mean() < self.P['board_s_max'] and roi[:, 2].mean() > self.P['board_v_min']

    def detect(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        dets = []
        for color, ranges in COLORS.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                a = cv2.contourArea(c)
                if a < self.P['min_area_px']:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                if not self._on_board(hsv, x, y, w, h):
                    continue
                shp = shape_of(c, a)
                if shp is None:
                    continue
                dets.append({'name': f'{color}_{shp}', 'color': color, 'u': x + w / 2.0, 'box': (x, y, w, h)})
        dets.sort(key=lambda d: d['u'])
        return dets

    def _cb_img(self, msg):
        if not self.active:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_t < self.period:
            return
        self.last_t = now
        bgr = image_to_bgr(msg)
        if bgr is None:
            self.get_logger().warn(f'지원하지 않는 인코딩 {msg.encoding}', throttle_duration_sec=5.0)
            return
        dets = self.detect(bgr)
        order = tuple(d['name'] for d in dets)
        if len(order) == 3:
            self.votes.append(order)
        best, hits = None, 0
        if self.votes:
            best, hits = collections.Counter(self.votes).most_common(1)[0]
        idx = -1
        if best is not None and hits >= int(self.P['vote_min_hits']) and self.target in best:
            idx = best.index(self.target)
        self.pub_idx.publish(Int32(data=idx))
        if best is not None:
            self.pub_order.publish(String(data=','.join(f'{i}:{s}' for i, s in enumerate(best))))
        self.get_logger().info(f'보임 {list(order)} | 확정 {list(best) if best else None} ({hits}표) → {self.target} = {idx}',
                               throttle_duration_sec=2.0)
        ov = bgr.copy()
        for d in dets:
            x, y, w, h = d['box']
            cv2.rectangle(ov, (x, y), (x + w, y + h), DRAW[d['color']], 2)
            cv2.putText(ov, d['name'], (x, max(10, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, DRAW[d['color']], 1)
        cv2.putText(ov, f'target {self.target} -> bay {idx}', (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2)
        ok, jpg = cv2.imencode('.jpg', ov, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            out = CompressedImage(format='jpeg', data=jpg.tobytes())
            out.header = msg.header
            self.pub_ov.publish(out)


def main():
    rclpy.init()
    n = PlacardDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
