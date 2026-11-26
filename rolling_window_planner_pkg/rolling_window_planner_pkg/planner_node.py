#!/usr/bin/env python3
"""rolling window 점유 격자 + A* / RRT* 국소 경로계획 + pure pursuit 추종.

단독 시험용 제어기다. operation_mode gating 없이 입력이 살아 있으면 항상 명령을 낸다.
(collision_avoidance_node_livox 와 동시에 띄우지 말 것 — 둘 다 /vfh/command 를 발행한다.)

입력 (기존 auto_usv_pkg 규약 그대로)
    /usv/state/position_ned  geometry_msgs/Point   (pos_trans, x=N y=E)
    /usv/state/heading       std_msgs/Float32      (pos_trans, NED yaw rad, CW+)
    /usv/state/goal_ned      geometry_msgs/Point   (pos_trans, 현재 WP)   ← goal.source=topic
    /livox/lidar             sensor_msgs/PointCloud2 (바디: x=전방, y=좌측, z=위)
출력
    /vfh/command  geometry_msgs/Twist  linear.x = u [m/s], angular.z = 절대 NED yaw [rad]
    /vfh/oa_flag  std_msgs/Bool        True = 이 노드가 제어 중 (px4_cmd_pub 이 attitude 모드로 보냄)
      → px4_cmd_pub(auto_usv_pkg) 가 /fmu/in/offboard_control_mode, trajectory_setpoint 로 변환
디버그 (RViz Fixed Frame = world_enu)
    /rw_planner/grid (OccupancyGrid), /rw_planner/path (Path), /rw_planner/markers (MarkerArray)
    TF world_enu → <클라우드 frame_id>  (debug.publish_tf)
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from . import planners as P
from .grid import RollingGrid
from .pointcloud import cloud_to_body_xy

PARAMS = [
    ('planner.type', 'astar'),            # astar | rrtstar
    ('sys.control_rate_hz', 20.0),
    ('sys.plan_rate_hz', 2.0),
    ('sys.sensor_timeout_sec', 0.5),      # 위치·헤딩
    ('sys.cloud_timeout_sec', 0.5),
    # 목표
    ('goal.source', 'topic'),             # topic | ned | relative
    ('goal.x', 30.0),                     # ned: North [m] / relative: 전방 [m]
    ('goal.y', 0.0),                      # ned: East  [m] / relative: 좌측 [m]
    ('goal.tolerance_m', 2.0),
    ('goal.timeout_sec', 0.0),            # topic 목표 유효시간, 0 = 무제한
    # 격자
    ('grid.size_m', 30.0),
    ('grid.resolution_m', 0.25),
    ('grid.hit_inc', 0.5),
    ('grid.occ_thresh', 0.5),
    ('grid.tau_visible_sec', 1.5),
    ('grid.tau_memory_sec', 30.0),
    ('grid.memory_inner_r_m', 3.0),
    ('grid.visible_max_r_m', 14.0),
    # 비용
    ('cost.inflate_radius_m', 0.7),
    ('cost.band_m', 0.8),
    ('cost.band_weight', 3.0),
    ('cost.escape_penalty', 50.0),
    # 목표/출구 선정
    ('goal_sel.exit_margin_cells', 2),
    ('goal_sel.goal_search_r_m', 3.0),
    ('goal_sel.exit_angle_weight_m', 3.0),
    ('goal_sel.exit_keep_weight_m', 2.0),
    # RRT*
    ('rrt.max_iter', 2000),
    ('rrt.step_m', 1.5),
    ('rrt.radius_m', 3.0),
    ('rrt.goal_bias', 0.15),
    ('rrt.goal_tol_m', 0.75),
    ('rrt.time_budget_sec', 0.25),
    ('rrt.seed', -1),
    # 재계획
    ('replan.hysteresis', 0.2),
    ('replan.commit_while_valid', True),
    ('replan.max_commit_sec', 3.0),
    ('replan.min_remaining_m', 5.0),
    ('replan.goal_change_m', 1.0),
    # 후처리
    ('post.smooth_iters', 3),
    ('post.resample_m', 0.25),
    # 추종
    ('follow.lookahead_m', 2.5),
    ('follow.max_speed_m_s', 0.7),
    ('follow.min_speed_m_s', 0.25),
    ('follow.slow_heading_err_deg', 60.0),
    ('follow.slow_radius_m', 4.0),
    ('follow.max_yaw_rate_deg_s', 60.0),
    # 라이다
    ('lidar.ignore_radius_m', 0.5),
    ('lidar.max_range_m', 14.0),
    ('lidar.min_height_m', -0.3),
    ('lidar.max_height_m', 1.0),
    ('lidar.voxel_size_m', 0.1),
    ('lidar.cluster_min_points', 4),
    ('lidar.cluster_max_gap_m', 0.45),
    ('lidar.offset_x_m', 0.0),
    ('lidar.offset_y_m', 0.0),
    # 디버그
    ('debug.world_frame', 'world_enu'),
    ('debug.publish_tf', True),
]


def body_to_ned(xy: np.ndarray, p: np.ndarray, h: float) -> np.ndarray:
    """바디(x=전방, y=좌측) → NED. 좌측 단위벡터 NED = (sin h, −cos h)."""
    c, s = math.cos(h), math.sin(h)
    return np.column_stack([p[0] + xy[:, 0] * c + xy[:, 1] * s,
                            p[1] + xy[:, 0] * s - xy[:, 1] * c])


class RollingWindowPlanner(Node):

    def __init__(self):
        super().__init__('rw_planner')
        self.declare_parameters('', PARAMS)
        self.p = {k: self.get_parameter(k).value for k, _ in PARAMS}
        p = self.p
        if p['planner.type'] not in ('astar', 'rrtstar'):
            raise ValueError(f"planner.type 은 astar | rrtstar : {p['planner.type']}")
        if p['goal.source'] not in ('topic', 'ned', 'relative'):
            raise ValueError(f"goal.source 는 topic | ned | relative : {p['goal.source']}")
        seed = int(p['rrt.seed'])
        self.rng = np.random.default_rng(None if seed < 0 else seed)

        self.grid = RollingGrid(p['grid.size_m'], p['grid.resolution_m'])
        self.res = self.grid.res

        # 상태
        self.pos = None
        self.hdg = None
        self.t_pos = self.t_hdg = self.t_cloud = self.t_goal = None
        self.goal = None
        if p['goal.source'] == 'ned':
            self.goal = np.array([p['goal.x'], p['goal.y']], dtype=float)
        self.t_grid = None
        self.cloud_frame = 'livox_frame'

        self.path = None            # (K,2) NED
        self.path_is_exit = False
        self.path_wp = None         # 계획 당시 WP
        self.path_t = None          # 계획(채택) 시각 [ns]
        self.follow_idx = 0
        self.exit_bearing = None
        self.last_yaw = None
        self.arrived = False
        self.status = 'INIT'
        self.lookahead_ned = None
        self.goal_used = None
        self.plan_ms = 0.0

        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Point, '/usv/state/position_ned', self.cb_pos, sensor_qos)
        self.create_subscription(Float32, '/usv/state/heading', self.cb_hdg, sensor_qos)
        self.create_subscription(Point, '/usv/state/goal_ned', self.cb_goal, sensor_qos)
        self.create_subscription(PointCloud2, '/livox/lidar', self.cb_cloud, sensor_qos)

        self.pub_cmd = self.create_publisher(Twist, '/vfh/command', 10)
        self.pub_flag = self.create_publisher(Bool, '/vfh/oa_flag', 10)
        self.pub_grid = self.create_publisher(OccupancyGrid, '/rw_planner/grid', 1)
        self.pub_path = self.create_publisher(Path, '/rw_planner/path', 1)
        self.pub_mk = self.create_publisher(MarkerArray, '/rw_planner/markers', 1)
        self.tf_br = TransformBroadcaster(self) if p['debug.publish_tf'] else None

        self.create_timer(1.0 / p['sys.plan_rate_hz'], self.plan_loop)
        self.create_timer(1.0 / p['sys.control_rate_hz'], self.control_loop)
        self.get_logger().info(
            f"rw_planner ready — planner={p['planner.type']}, goal={p['goal.source']}, "
            f"window {self.grid.n}x{self.grid.n} @ {self.res} m")

    # ── 콜백 ──────────────────────────────────────────────────────────────
    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def cb_pos(self, m: Point):
        self.pos = np.array([m.x, m.y])
        self.t_pos = self.now_ns()
        self._init_relative_goal()

    def cb_hdg(self, m: Float32):
        self.hdg = float(m.data)
        self.t_hdg = self.now_ns()
        self._init_relative_goal()

    def _init_relative_goal(self):
        if self.p['goal.source'] == 'relative' and self.goal is None \
                and self.pos is not None and self.hdg is not None:
            off = np.array([[self.p['goal.x'], self.p['goal.y']]])
            self.goal = body_to_ned(off, self.pos, self.hdg)[0]
            self.get_logger().info(f'relative 목표 고정: NED ({self.goal[0]:.1f}, {self.goal[1]:.1f})')

    def cb_goal(self, m: Point):
        if self.p['goal.source'] != 'topic':
            return
        g = np.array([m.x, m.y])
        if self.goal is None or np.linalg.norm(g - self.goal) > 0.5:
            self.arrived = False
            self.get_logger().info(f'새 WP: NED ({g[0]:.1f}, {g[1]:.1f})')
        self.goal = g
        self.t_goal = self.now_ns()

    def cb_cloud(self, msg: PointCloud2):
        self.cloud_frame = msg.header.frame_id or self.cloud_frame
        if self.pos is None or self.hdg is None:
            return
        p = self.p
        now = self.now_ns()
        self.t_cloud = now
        xy = cloud_to_body_xy(msg, p['lidar.ignore_radius_m'], p['lidar.max_range_m'],
                              p['lidar.min_height_m'], p['lidar.max_height_m'],
                              p['lidar.voxel_size_m'], p['lidar.cluster_min_points'],
                              p['lidar.cluster_max_gap_m'])
        if len(xy):
            xy = xy + np.array([p['lidar.offset_x_m'], p['lidar.offset_y_m']])
        pts = body_to_ned(xy, self.pos, self.hdg) if len(xy) else np.empty((0, 2))
        dt = 0.0 if self.t_grid is None else (now - self.t_grid) * 1e-9
        self.t_grid = now
        self.grid.recenter(self.pos)
        self.grid.update(pts, self.pos, dt, p['grid.hit_inc'], p['grid.tau_visible_sec'],
                         p['grid.tau_memory_sec'], p['grid.memory_inner_r_m'],
                         p['grid.visible_max_r_m'])

    # ── 공통 판정 ─────────────────────────────────────────────────────────
    def _stale(self, t, timeout, now):
        return t is None or (now - t) * 1e-9 > timeout

    def _inputs_ok(self, now):
        p = self.p
        return not (self._stale(self.t_pos, p['sys.sensor_timeout_sec'], now)
                    or self._stale(self.t_hdg, p['sys.sensor_timeout_sec'], now)
                    or self._stale(self.t_cloud, p['sys.cloud_timeout_sec'], now))

    def _goal_valid(self, now):
        if self.goal is None:
            return False
        to = self.p['goal.timeout_sec']
        if self.p['goal.source'] == 'topic' and to > 0.0 and self._stale(self.t_goal, to, now):
            return False
        return True

    # ── 계획 ──────────────────────────────────────────────────────────────
    def plan_loop(self):
        now = self.now_ns()
        if self.grid.origin is None or not self._inputs_ok(now) or not self._goal_valid(now):
            self._publish_debug(None)
            return
        p = self.p
        if np.linalg.norm(self.goal - self.pos) < p['goal.tolerance_m']:
            self.arrived = True
        if self.arrived:
            self._publish_debug(None)
            return

        t0 = time.monotonic()
        self.grid.recenter(self.pos)
        cost, dist, _ = self.grid.costmap(p['grid.occ_thresh'], p['cost.inflate_radius_m'],
                                          p['cost.band_m'], p['cost.band_weight'])
        s = self.grid.ned_to_local(self.pos)
        cost = P.escape_adjusted_cost(cost, dist, P.loc_to_cell(s, self.res),
                                      p['cost.inflate_radius_m'], p['cost.escape_penalty'])
        wp_loc = self.grid.ned_to_local(self.goal)

        # 이전 경로 평가 (commitment / 히스테리시스)
        old_score, old_ok, old_rem = math.inf, False, 0.0
        if self.path is not None and self.path_wp is not None \
                and np.linalg.norm(self.path_wp - self.goal) <= p['replan.goal_change_m']:
            rem = self._remaining_path()
            if rem is not None and len(rem) >= 2:
                rem_loc = self.grid.ned_to_local(rem)
                c = P.path_cost(rem_loc, cost, self.res)
                if math.isfinite(c):
                    old_ok = True
                    old_rem = P.path_length(rem)
                    old_score = c + float(np.linalg.norm(rem[-1] - self.goal))
        age = math.inf if self.path_t is None else (now - self.path_t) * 1e-9
        near_end = self.path_is_exit and old_rem < p['replan.min_remaining_m']
        if old_ok and p['replan.commit_while_valid'] and age < p['replan.max_commit_sec'] and not near_end:
            self.status = 'COMMIT'
            self._publish_debug(cost)
            return

        sel = P.select_goal(cost, self.res, s, wp_loc,
                            exit_margin_cells=p['goal_sel.exit_margin_cells'],
                            goal_search_r=p['goal_sel.goal_search_r_m'],
                            exit_angle_weight_m=p['goal_sel.exit_angle_weight_m'],
                            exit_keep_weight_m=p['goal_sel.exit_keep_weight_m'],
                            prev_exit_bearing=self.exit_bearing)
        new_path, new_score, is_exit, bearing = None, math.inf, False, None
        if sel is not None:
            goal_loc, is_exit, bearing = sel
            self.goal_used = self.grid.local_to_ned(goal_loc)
            if p['planner.type'] == 'astar':
                raw = P.astar(cost, self.res, s, goal_loc)
            else:
                raw = P.rrt_star(cost, self.res, s, goal_loc,
                                 max_iter=int(p['rrt.max_iter']), step_m=p['rrt.step_m'],
                                 radius_m=p['rrt.radius_m'], goal_bias=p['rrt.goal_bias'],
                                 goal_tol_m=p['rrt.goal_tol_m'],
                                 time_budget_s=p['rrt.time_budget_sec'], rng=self.rng)
            if raw is not None:
                sm = P.postprocess(raw, cost, self.res, int(p['post.smooth_iters']), p['post.resample_m'])
                c = P.path_cost(sm, cost, self.res)
                if math.isfinite(c):
                    new_path = self.grid.local_to_ned(sm)
                    new_score = c + float(np.linalg.norm(new_path[-1] - self.goal))
        self.plan_ms = (time.monotonic() - t0) * 1000.0

        take_new = new_path is not None and (
            not old_ok or new_score < old_score * (1.0 - p['replan.hysteresis']) or near_end)
        if take_new:
            self.path, self.path_is_exit, self.path_wp = new_path, is_exit, self.goal.copy()
            self.path_t, self.follow_idx = now, 0
            if is_exit:
                self.exit_bearing = bearing
            self.status = f'NEW {"exit" if is_exit else "wp"} ({self.plan_ms:.0f} ms)'
        elif old_ok:
            self.path_t = now          # 비교했고 이전 경로가 이겼다 → commit 타이머 재시작
            self.status = f'KEEP (new {new_score:.1f} vs old {old_score:.1f})'
        else:
            self.path = None
            self.status = 'NO PATH'
            self.get_logger().warn(f'경로 없음 ({p["planner.type"]}, goal sel={"ok" if sel else "none"}) — 정지',
                                   throttle_duration_sec=1.0)
        self._publish_debug(cost)

    def _remaining_path(self):
        if self.path is None:
            return None
        self._update_follow_idx()
        rem = self.path[self.follow_idx:]
        return np.vstack([self.pos, rem]) if len(rem) else None

    def _update_follow_idx(self):
        lo = self.follow_idx
        hi = min(len(self.path), lo + 60)
        d = np.linalg.norm(self.path[lo:hi] - self.pos, axis=1)
        self.follow_idx = lo + int(np.argmin(d))

    # ── 제어 ──────────────────────────────────────────────────────────────
    def control_loop(self):
        now = self.now_ns()
        if self.pos is None or self.hdg is None:
            return
        self._broadcast_tf()
        if self.last_yaw is None:
            self.last_yaw = self.hdg
        if not self._inputs_ok(now):
            self._send(0.0, self.hdg, False)
            self.get_logger().warn('입력 stale (위치/헤딩/클라우드) — 정지', throttle_duration_sec=2.0)
            return
        if not self._goal_valid(now):
            self._send(0.0, self.hdg, False)
            self.get_logger().info('목표 없음 — 대기', throttle_duration_sec=5.0)
            return
        p = self.p
        if self.arrived or np.linalg.norm(self.goal - self.pos) < p['goal.tolerance_m']:
            self.arrived = True
            self.status = 'ARRIVED'
            self._send(0.0, self.last_yaw, True)
            return
        if self.path is None:
            self._send(0.0, self.last_yaw, True)
            return

        # pure pursuit
        self._update_follow_idx()
        L = p['follow.lookahead_m']
        acc, la = 0.0, self.path[-1]
        prev = self.pos
        for q in self.path[self.follow_idx:]:
            acc += float(np.linalg.norm(q - prev))
            prev = q
            if acc >= L:
                la = q
                break
        self.lookahead_ned = la
        d = la - self.pos
        if np.linalg.norm(d) < 0.3:
            d = self.goal - self.pos
        target = math.atan2(d[1], d[0])
        dt = 1.0 / p['sys.control_rate_hz']
        max_step = math.radians(p['follow.max_yaw_rate_deg_s']) * dt
        yaw = P.pi2pi(self.last_yaw + float(np.clip(P.pi2pi(target - self.last_yaw), -max_step, max_step)))

        err = abs(P.pi2pi(target - self.hdg))
        vmax, vmin = p['follow.max_speed_m_s'], p['follow.min_speed_m_s']
        slow = math.radians(p['follow.slow_heading_err_deg'])
        v = vmin if err >= slow else vmax - (vmax - vmin) * err / slow
        dgoal = float(np.linalg.norm(self.goal - self.pos))
        v = min(v, max(vmin, vmax * dgoal / max(p['follow.slow_radius_m'], 1e-3)))
        self._send(v, yaw, True)

    def _send(self, u, yaw, flag):
        self.last_yaw = float(yaw)
        m = Twist()
        m.linear.x, m.angular.z = float(u), float(yaw)
        self.pub_cmd.publish(m)
        self.pub_flag.publish(Bool(data=bool(flag)))

    # ── 디버그 ────────────────────────────────────────────────────────────
    @staticmethod
    def _enu(ned):
        return float(ned[1]), float(ned[0])

    def _broadcast_tf(self):
        if self.tf_br is None:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.p['debug.world_frame']
        t.child_frame_id = self.cloud_frame
        t.transform.translation.x, t.transform.translation.y = self._enu(self.pos)
        yaw_enu = math.pi / 2.0 - self.hdg
        t.transform.rotation.z = math.sin(yaw_enu / 2.0)
        t.transform.rotation.w = math.cos(yaw_enu / 2.0)
        self.tf_br.sendTransform(t)

    def _publish_debug(self, cost):
        frame = self.p['debug.world_frame']
        stamp = self.get_clock().now().to_msg()
        if cost is not None and self.pub_grid.get_subscription_count() > 0:
            g = OccupancyGrid()
            g.header.frame_id, g.header.stamp = frame, stamp
            g.info.resolution = float(self.res)
            g.info.width = g.info.height = self.grid.n          # 행 = North(i) = y, 열 = East(j) = x
            o = self.grid.origin_ned()
            g.info.origin.position.x, g.info.origin.position.y = float(o[1]), float(o[0])
            g.info.origin.orientation.w = 1.0
            bw = max(self.p['cost.band_weight'], 1e-6)
            data = np.clip((cost - 1.0) / bw * 60.0, 0, 60)
            data[~np.isfinite(cost) | (cost >= self.p['cost.escape_penalty'])] = 99
            data[self.grid.val >= self.p['grid.occ_thresh']] = 100
            g.data = data.astype(np.int8).ravel().tolist()
            self.pub_grid.publish(g)
        if self.path is not None and self.pub_path.get_subscription_count() > 0:
            pm = Path()
            pm.header.frame_id, pm.header.stamp = frame, stamp
            for q in self.path:
                ps = PoseStamped()
                ps.header = pm.header
                ps.pose.position.x, ps.pose.position.y = self._enu(q)
                ps.pose.orientation.w = 1.0
                pm.poses.append(ps)
            self.pub_path.publish(pm)
        if self.pub_mk.get_subscription_count() == 0 or self.pos is None:
            return
        ma = MarkerArray()

        def sphere(mid, ned, rgb, scale=0.6):
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, stamp
            m.ns, m.id, m.type, m.action = 'rw', mid, Marker.SPHERE, Marker.ADD
            if ned is None:
                m.action = Marker.DELETE
            else:
                m.pose.position.x, m.pose.position.y = self._enu(ned)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 0.9)
            return m

        ma.markers.append(sphere(0, self.goal, (0.1, 0.4, 1.0), 0.8))         # WP 파랑
        ma.markers.append(sphere(1, self.goal_used, (0.1, 1.0, 0.2)))          # 계획 목표/출구 초록
        ma.markers.append(sphere(2, self.lookahead_ned, (1.0, 0.9, 0.1), 0.4))  # lookahead 노랑
        t = Marker()
        t.header.frame_id, t.header.stamp = frame, stamp
        t.ns, t.id, t.type, t.action = 'rw', 3, Marker.TEXT_VIEW_FACING, Marker.ADD
        t.pose.position.x, t.pose.position.y = self._enu(self.pos)
        t.pose.position.z = 2.0
        t.pose.orientation.w = 1.0
        t.scale.z = 0.6
        t.color.r = t.color.g = t.color.b = t.color.a = 1.0
        t.text = f"[{self.p['planner.type']}] {self.status}"
        ma.markers.append(t)
        self.pub_mk.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = RollingWindowPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
