"""PointCloud2 → 바디 2D 장애물 점.

auto_usv_pkg/collision_avoidance_node_livox.py 의 파서·필터를 옮겨 왔다
(패키지 간 import 의존을 만들지 않으려고 복사). 바디 프레임: x=전방, y=좌측.
rolling window 는 360° 를 다 쓰므로 FOV 필터는 없다.
"""
import numpy as np
from sensor_msgs.msg import PointCloud2

_FLOAT32 = 7  # sensor_msgs/PointField.FLOAT32


def parse_pc2_xyz(msg: PointCloud2) -> np.ndarray:
    """PointCloud2 → (N,3) float32. x/y/z 오프셋만 읽는다 (Livox 혼합 dtype 안전)."""
    info = {f.name: (f.offset, f.datatype) for f in msg.fields if f.name in ('x', 'y', 'z')}
    if len(info) != 3 or any(info[k][1] != _FLOAT32 for k in 'xyz'):
        return np.empty((0, 3), dtype=np.float32)
    step = msg.point_step
    n_pts = msg.width * msg.height
    if step <= 0 or n_pts == 0:
        return np.empty((0, 3), dtype=np.float32)
    buf = msg.data
    try:
        n_bytes = len(buf)
    except TypeError:
        buf = bytes(buf)
        n_bytes = len(buf)
    n_pts = min(n_pts, n_bytes // step)
    if n_pts == 0:
        return np.empty((0, 3), dtype=np.float32)
    f4 = '>f4' if msg.is_bigendian else '<f4'
    dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': [f4, f4, f4],
                   'offsets': [info['x'][0], info['y'][0], info['z'][0]], 'itemsize': step})
    arr = np.frombuffer(buf, dtype=dt, count=n_pts)
    out = np.empty((n_pts, 3), dtype=np.float32)
    out[:, 0], out[:, 1], out[:, 2] = arr['x'], arr['y'], arr['z']
    return out


def voxel_downsample_2d(xy: np.ndarray, voxel_m: float) -> np.ndarray:
    if len(xy) <= 1 or voxel_m <= 0.0:
        return xy
    cells = np.floor(xy / voxel_m).astype(np.int64)
    cx = cells[:, 0] - cells[:, 0].min()
    cy = cells[:, 1] - cells[:, 1].min()
    _, idx = np.unique(cx * (cy.max() + 1) + cy, return_index=True)
    return xy[np.sort(idx)]


def cluster_filter(xy: np.ndarray, min_pts: int, max_gap: float) -> np.ndarray:
    """각도순 정렬 후 인접 간격으로 끊어, min_pts 미만 묶음(고립 노이즈)을 버린다."""
    if len(xy) == 0 or min_pts <= 1:
        return xy
    xy = xy[np.argsort(np.arctan2(xy[:, 1], xy[:, 0]))]
    gaps = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    breaks = np.flatnonzero(gaps > max_gap)
    starts = np.concatenate([[0], breaks + 1])
    ends = np.concatenate([breaks + 1, [len(xy)]])
    keep = np.zeros(len(xy), dtype=bool)
    for s, e in zip(starts, ends):
        if e - s >= min_pts:
            keep[s:e] = True
    return xy[keep]


def cloud_to_body_xy(msg: PointCloud2, ignore_r: float, max_r: float,
                     min_z: float, max_z: float, voxel_m: float,
                     cluster_min: int, cluster_gap: float) -> np.ndarray:
    xyz = parse_pc2_xyz(msg)
    if len(xyz) == 0:
        return np.empty((0, 2))
    z = xyz[:, 2]                       # float32 그대로 비교 (경계값 탈락 방지, 원본 노드 주석 참고)
    x = xyz[:, 0].astype(np.float64)
    y = xyz[:, 1].astype(np.float64)
    r2 = x * x + y * y
    keep = (np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
            & (z >= min_z) & (z <= max_z)
            & (r2 > ignore_r * ignore_r) & (r2 < max_r * max_r))
    if not keep.any():
        return np.empty((0, 2))
    xy = np.column_stack([x[keep], y[keep]])
    xy = voxel_downsample_2d(xy, voxel_m)
    return cluster_filter(xy, cluster_min, cluster_gap)
