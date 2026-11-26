"""오프라인 검증: 합성 맵에서 A*/RRT* 경로가 장애물을 피하고 inflate 를 침범하지 않는지."""
import math
import time

import numpy as np

from rolling_window_planner_pkg.grid import RollingGrid
from rolling_window_planner_pkg import planners as P

RES, SIZE, INFL, BAND = 0.25, 30.0, 0.7, 0.8


def make_grid(obstacles_ned, robot=(0.0, 0.0)):
    g = RollingGrid(SIZE, RES)
    g.recenter(np.array(robot))
    g.update(np.array(obstacles_ned), np.array(robot), 0.0, 1.0, 1.0, 30.0, 3.0, 15.0)
    return g


def wall(n0, e_from, e_to, step=0.2):
    return [(n0, e) for e in np.arange(e_from, e_to, step)]


def plan(g, robot, wp, which):
    cost, dist, _ = g.costmap(0.5, INFL, BAND, 3.0)
    s = g.ned_to_local(robot)
    cost = P.escape_adjusted_cost(cost, dist, P.loc_to_cell(s, RES), INFL, 50.0)
    sel = P.select_goal(cost, RES, s, g.ned_to_local(wp), exit_margin_cells=2, goal_search_r=3.0,
                        exit_angle_weight_m=3.0, exit_keep_weight_m=0.0, prev_exit_bearing=None)
    assert sel is not None
    goal, is_exit, _ = sel
    t = time.monotonic()
    if which == 'astar':
        raw = P.astar(cost, RES, s, goal)
    else:
        raw = P.rrt_star(cost, RES, s, goal, rng=np.random.default_rng(0), time_budget_s=0.5)
    dt = time.monotonic() - t
    assert raw is not None, which
    path = P.postprocess(raw, cost, RES, 3, 0.25)
    return path, cost, dist, goal, is_exit, dt


def min_clear(path_loc, dist):
    c = np.floor(path_loc / RES).astype(int)
    return float(dist[c[:, 0], c[:, 1]].min())


def check(which):
    # 정면 벽(북쪽 6 m, 동 −3~+4) + 부표 하나, WP 는 window 밖 북쪽 40 m
    obs = wall(6.0, -3.0, 4.0) + [(10.0, -5.0)]
    g = make_grid(obs)
    path, cost, dist, goal, is_exit, dt = plan(g, np.array([0.0, 0.0]), np.array([40.0, 0.5]), which)
    assert is_exit
    assert math.isfinite(P.path_cost(path, cost, RES))
    mc = min_clear(path, dist)
    assert mc >= INFL - RES, mc
    print(f'{which}: {dt*1000:.0f} ms, len {P.path_length(path):.1f} m, min clear {mc:.2f} m, '
          f'exit {g.local_to_ned(goal).round(1)}')

    # 출발점이 inflate 안 (부표 0.7 m 옆) → 빠져나가는 경로가 있어야 함
    g2 = make_grid([(0.7, 0.0)])
    path2, cost2, *_ = plan(g2, np.array([0.0, 0.0]), np.array([0.0, 8.0]), which)
    assert path2 is not None and len(path2) >= 2


def test_astar():
    check('astar')


def test_rrt_star():
    check('rrtstar')


def test_grid_shift_keeps_memory():
    g = make_grid([(5.0, 0.0)])
    g.recenter(np.array([3.3, 1.1]))
    c = g.ned_to_cell(np.array([5.0, 0.0]))
    assert g.val[c[0], c[1]] >= 0.99
    # 보이는 링 밖(근거리 2 m)이면 천천히 decay
    g.update(np.empty((0, 2)), np.array([3.3, 1.1]), 1.0, 1.0, 1.0, 30.0, 3.0, 15.0)
    assert g.val[c[0], c[1]] > 0.9


if __name__ == '__main__':
    test_astar(); test_rrt_star(); test_grid_shift_keeps_memory(); print('OK')
