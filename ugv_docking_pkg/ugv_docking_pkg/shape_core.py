#!/usr/bin/env python3
"""
shape_core.py — 도킹 베이 표식(빨간 네모 / 파란 세모 / 노란 원) 검출 (ROS 비의존)
────────────────────────────────────────────────────────────────────────
KABOAT 2026 도킹 스테이션 각 베이 위에 붙는 표식을 OpenCV 로 찾고,
화면 왼쪽→오른쪽 순서로 0, 1, 2 번호를 매긴다.

  1) HSV 색 마스크 (색마다 하나) + 열림/닫힘
  2) 윤곽선 → 다각형 근사로 모양 판정
       red    → 꼭짓점 4개, 가로세로비 ~1, 볼록       = 'red_square'
       blue   → 꼭짓점 3~5개, 외접삼각형 채움비 높음    = 'blue_triangle'
       yellow → 원형도 4πA/P² 높음, 꼭짓점 많음        = 'yellow_circle'
     색과 모양이 둘 다 맞아야 인정한다 (빨간 나무, 파란 부유 블록 등 배경 배제).
  3) ShapeVoter: 최근 N 프레임 동안 충분히 본 도형만 남기고, x 중앙값으로 좌→우 정렬

좌표: 이미지 픽셀 (x 오른쪽). '좌→우' 는 카메라 화면 기준이다.
"""
from __future__ import annotations
from collections import deque
import cv2
import numpy as np

SHAPES = ('red_square', 'blue_triangle', 'yellow_circle')

DEFAULT_PARAMS = {
    # HSV 범위 (OpenCV: H 0~179). 빨강은 두 구간.
    'red_lo1': (0, 110, 70),   'red_hi1': (10, 255, 255),
    'red_lo2': (170, 110, 70), 'red_hi2': (179, 255, 255),
    'blue_lo': (100, 130, 50), 'blue_hi': (128, 255, 255),   # 물(청록 H≈85~95)은 제외
    'yellow_lo': (18, 110, 110), 'yellow_hi': (35, 255, 255),
    'min_area_px': 150.0,        # 너무 작은 블롭 제외
    'max_area_frac': 0.08,       # 화면의 8% 넘는 블롭 제외 (부유 블록 덩어리 등)
    'roi_bottom_frac': 0.72,     # 이미지 아래쪽(자기 선체)은 제외: y > H*이 값
    'approx_eps_frac': 0.04,     # approxPolyDP epsilon = 둘레 × 이 값
    'min_solidity': 0.85,        # 면적 / 볼록껍질 면적
    'square_aspect_tol': 0.35,   # 네모 가로세로비 1±이 값
    'square_min_extent': 0.75,   # 네모 면적 / 최소외접사각형 면적
    'circle_min_circularity': 0.78,
    'triangle_min_fill': 0.80,   # 면적 / 최소외접삼각형 면적
}


def _mask(hsv, lo, hi):
    return cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))


def color_masks(bgr, p):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    red = _mask(hsv, p['red_lo1'], p['red_hi1']) | _mask(hsv, p['red_lo2'], p['red_hi2'])
    blue = _mask(hsv, p['blue_lo'], p['blue_hi'])
    yellow = _mask(hsv, p['yellow_lo'], p['yellow_hi'])
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    out = {}
    for name, m in (('red', red), ('blue', blue), ('yellow', yellow)):
        m[int(m.shape[0] * p['roi_bottom_frac']):, :] = 0
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
        out[name] = m
    return out


def _classify(cnt, color, p):
    """윤곽선 하나 → 도형 이름 또는 None."""
    area = cv2.contourArea(cnt)
    peri = cv2.arcLength(cnt, True)
    if peri <= 0:
        return None
    hull_area = cv2.contourArea(cv2.convexHull(cnt))
    if hull_area <= 0 or area / hull_area < p['min_solidity']:
        return None
    approx = cv2.approxPolyDP(cnt, p['approx_eps_frac'] * peri, True)
    nv = len(approx)
    if color == 'red' and nv == 4:
        (_, (w, h), _) = cv2.minAreaRect(cnt)
        if min(w, h) <= 0:
            return None
        if abs(w / h - 1.0) <= p['square_aspect_tol'] and area / (w * h) >= p['square_min_extent']:
            return 'red_square'
    elif color == 'blue' and 3 <= nv <= 5:
        # 작은 세모는 꼭짓점이 뭉개져 nv=4 가 나온다 → 최소 외접 삼각형 대비 면적비로 판정
        # (세모 ≈0.9, 네모 ≈0.5, 원 ≈0.6)
        _, tri = cv2.minEnclosingTriangle(cnt)
        tri_area = cv2.contourArea(tri) if tri is not None else 0.0
        if tri_area > 0 and area / tri_area >= p['triangle_min_fill']:
            return 'blue_triangle'
    elif color == 'yellow' and nv >= 6:
        if 4.0 * np.pi * area / (peri * peri) >= p['circle_min_circularity']:
            return 'yellow_circle'
    return None


def detect_shapes(bgr, p=None):
    """BGR 이미지 → [{'shape','cx','cy','area','box'}]. 같은 도형이 여럿이면 가장 큰 것만."""
    p = p or DEFAULT_PARAMS
    H, W = bgr.shape[:2]
    max_area = p['max_area_frac'] * H * W
    best = {}
    for color, m in color_masks(bgr, p).items():
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            a = cv2.contourArea(c)
            if a < p['min_area_px'] or a > max_area:
                continue
            s = _classify(c, color, p)
            if s is None:
                continue
            if s not in best or a > best[s]['area']:
                M = cv2.moments(c)
                best[s] = {'shape': s, 'cx': M['m10'] / M['m00'], 'cy': M['m01'] / M['m00'],
                           'area': a, 'box': cv2.boundingRect(c)}
    return list(best.values())


class ShapeVoter:
    """최근 window 프레임에서 min_hits 번 이상 본 도형만 인정, x 중앙값으로 좌→우 정렬."""

    def __init__(self, window=15, min_hits=8):
        self.window = window
        self.min_hits = min_hits
        self.hist = deque(maxlen=window)   # 프레임별 {shape: cx}

    def reset(self):
        self.hist.clear()

    def update(self, dets):
        self.hist.append({d['shape']: d['cx'] for d in dets})
        xs = {s: [f[s] for f in self.hist if s in f] for s in SHAPES}
        ok = {s: float(np.median(v)) for s, v in xs.items() if len(v) >= self.min_hits}
        order = sorted(ok, key=ok.get)                  # 좌→우
        return {
            'order': order,                              # 예: ['blue_triangle', 'red_square', 'yellow_circle']
            'index': {s: order.index(s) for s in order}, # 도형 → 0,1,2 (좌→우)
            'complete': len(order) == len(SHAPES),
        }


def draw_overlay(bgr, dets, result=None):
    img = bgr.copy()
    col = {'red_square': (0, 0, 255), 'blue_triangle': (255, 0, 0), 'yellow_circle': (0, 220, 255)}
    for d in dets:
        x, y, w, h = d['box']
        cv2.rectangle(img, (x, y), (x + w, y + h), col[d['shape']], 2)
        label = d['shape']
        if result and d['shape'] in result['index']:
            label = f"{result['index'][d['shape']]}:{label}"
        cv2.putText(img, label, (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col[d['shape']], 1)
    if result is not None:
        txt = ' '.join(f"{i}={s}" for i, s in enumerate(result['order'])) or 'searching'
        cv2.putText(img, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
    return img
