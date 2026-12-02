"""vrx_jev_supervisor — Jev(TypeSafe System One, OpenRouter) 미션 감독 노드 · 관찰 모드 (2026-12-01)

하는 일
  1 Hz 로 지금 상황을 JSON state 로 묶어 Jev 에 묻고, 답(확률)을 기록·발행만 한다.
  ★ 관찰 모드: 어떤 제어·계획 토픽에도 쓰지 않는다. 미션 동작은 Jev 가 있든 없든 같다.

  질문 (모든 모드)  stuck  noul    — 밀고 있는데 못 가는가 (추력 대비 이동)
         (모든 모드)  loop   noul    — 많이 움직였는데 제자리를 맴도는가 (local minimum)
         (mode 3)   action choice  — 지금 국소 계획기에 맞는 회복 행동 (겹치지 않게 조건으로 나눔)
                    risk   score   — 충돌 위험 low/medium/high

  v2 (2026-12-01, M7 오판 2종 반영)
    - M7: 도킹 관찰점 대기(의도한 정지)를 stuck 0.7+ 로, S 자 경로(목표에서 잠깐 멀어짐)를 next_gate 로 봄
    - 추력 특징 추가: 10 s 평균 전진 추력 Fx = FL + FR (부호 그대로), 부호 바뀐 횟수, 기대 속도
        정상상태 Fx = Xu·u + Xuu·u²  (Xu 100, Xuu 150, term_project_script_1.m) → u_exp, 효율 = 실제 속도 / u_exp
      한 방향으로 계속 밀면서 효율이 낮으면 갇힘, Fx 평균이 0 근처에서 오가면 유지(DP·도킹 대기), FL ≈ −FR 은 제자리 회전
    - 진행 판단은 목표 거리 대신 순 이동 / 경로 길이
    - 같은 특징으로 규칙 판정(rule_stuck, rule_loop)도 CSV 에 같이 남김 → 규칙 vs Jev 비교용

  v3 (2026-12-02, M9 반영) — back_off 기준을 라이다 거리 → "앞으로 미는데(Fx > 0) 효율 ≈ 0" 으로.
    M9 에서 펜더가 라이다 최소거리·선수 사각 안이라 front 10~13 m 로 보여 back_off 를 한 번도 안 골랐다.
    vrx_rw_front 의 회복 상태(/rw_front/recover)를 state.recovery 로 넣음. 여전히 이 노드는 제어 토픽에 안 쓴다
    (회복 동작은 rw_front 가 하고, 이 노드의 stuck_p 는 rw_front 가 교차 확인용으로 읽음).

  API 호출은 별도 스레드. 이전 호출이 안 끝났으면 그 tick 은 건너뛴다 (콜백 안 막음).
  키(OPENROUTER_API_KEY)가 없거나 enable:=false 면 state 만 기록한다.

  구독  /usv/state/position_ned (Point), /usv/state/heading (Float32, NED rad)
        /usv/state/goal_ned (Point), /fmu/out/operation_mode (OperationMode)
        /rw_front/phase (Int32 1 entry 2 maze 3 exit 4 done)
        /kaboat/vfh/command (Twist, linear.x = u, angular.z = 절대 NED yaw), /kaboat/vfh/oa_flag (Bool)
        /wamv/thrusters/{left,right,bow}/thrust (Float64, N — Simulink 출력)
        /vrx/points_level (PointCloud2, 라이다 원점·수평)
  발행  /jev/advice       Float32MultiArray [stuck_p, action_idx, action_conf, risk_score, risk_conf, latency_ms, loop_p]
                          (action_idx: 0 continue 1 back_off 2 replan 3 next_gate, -1 = 질문 안 함 / 실패)
        /jev/advice_json  String  (state + answers 원본)
  기록  ~/capstone_ws/logs/jev/jev_<시각>.csv
"""
import csv
import json
import math
import os
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from px4_msgs.msg import OperationMode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32, Float32MultiArray, Float64, Int32, String

URL = 'https://openrouter.ai/api/v1/systemone'
MODE_NAME = {1: 'waypoint', 2: 'search_loiter', 3: 'obstacle_field', 4: 'docking', 5: 'buoy_gate', 6: 'station_keeping'}
PHASE_NAME = {1: 'entry_gate', 2: 'maze', 3: 'exit_gate', 4: 'done'}
ACTIONS = ['continue', 'back_off', 'replan', 'next_gate']

Q_STUCK = {
    'type': 'noul',
    'instructions': 'Is the boat stuck: pushing steadily in one direction but not moving? '
                    'Use `thrust_10s` and `motion_10s`. `thrust_10s.surge_mean_N` is the 10 s mean of the '
                    'signed forward thrust (left+right); `surge_sign_changes` counts how often it reversed. '
                    '`motion_10s.efficiency` = speed along the travelled path / speed this thrust should give '
                    'in open water. A boat that moves a lot but circles in place is NOT stuck (that is a loop). '
                    'Holding position (station keeping, waiting at a docking observe point) uses small thrust '
                    'that keeps reversing, so its mean is near zero — that is NOT stuck. Turning in place '
                    '(left = -right) also gives a near-zero surge mean and is NOT stuck.',
    'criteria': {'true': '|surge_mean_N| is large (over about 100 N) with few sign changes, yet efficiency is '
                         'low (under about 0.3): the hull barely moves at all',
                 'false': 'the boat moves as fast as its thrust implies, or the surge mean is near zero '
                          '(holding / turning in place)'},
}
Q_LOOP = {
    'type': 'noul',
    'instructions': 'Is the boat circling or oscillating in a small area (a local-minimum trap)? Compare '
                    '`motion_10s.path_m` (distance travelled along the track) with `motion_10s.net_m` '
                    '(straight-line displacement), and use `yaw_cmd_flips_30s`. A deliberate search loiter '
                    'around a buoy (mode search_loiter) is NOT a trap.',
    'criteria': {'true': 'path_m is at least about 4 m and net_m stays under about a third of path_m, '
                         'or (with path_m over about 4 m) the heading command keeps flipping',
                 'false': 'net_m is close to path_m (going somewhere), or path_m is under about 4 m '
                          '(holding position with small drift and jitter is not a trap), '
                          'or the mode is search_loiter'},
}
Q_ACTION = {
    'type': 'choice',
    'instructions': 'Inside the obstacle field, which recovery action fits the situation best right now? '
                    'Judge from `thrust_10s`, `motion_10s`, `yaw_cmd_flips_30s` and `recovery`. '
                    'The lidar cannot see objects closer than 1.5 m or low objects right at the bow, so '
                    '`nearest_front` may look clear even when the bow is pressed against something: trust thrust '
                    'versus motion over the lidar. Moving away from the goal for a while is normal on a winding '
                    'route and is not a reason to change anything. `recovery.state` other than idle means a '
                    'recovery manoeuvre is already running — then answer continue.',
    'criteria': {
        'continue': 'the boat is moving as its thrust implies (efficiency near 1, net_m over about 2 m in 10 s), '
                    'or a recovery manoeuvre is already running',
        'back_off': 'the boat is pushing forward (surge_mean_N over about 100 N, few sign changes) but barely '
                    'moving (efficiency under about 0.3) — something is in front even if the lidar shows nothing',
        'replan': 'the boat moves freely (efficiency high) but circles: path_m over about 4 m, net_m under a '
                  'third of path_m, heading command flipping',
        'next_gate': 'the boat is still stuck although back_off was already tried at least twice '
                     '(recovery.level 2 or more) and the maze phase has lasted over 60 s',
    },
}
Q_RISK = {
    'type': 'score',
    'instructions': 'How high is the collision risk in the next few seconds, given `nearest_front`, '
                    '`nearest_any` and `speed_mps`?',
    'criteria': ['low', 'medium', 'high'],
}


def parse_xyz(msg):
    info = {f.name: f.offset for f in msg.fields if f.name in ('x', 'y', 'z')}
    n = msg.width * msg.height
    if len(info) != 3 or n == 0:
        return np.empty((0, 3), np.float32)
    dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                   'offsets': [info['x'], info['y'], info['z']], 'itemsize': msg.point_step})
    a = np.frombuffer(bytes(msg.data), dtype=dt, count=min(n, len(msg.data) // msg.point_step))
    return np.column_stack([a['x'], a['y'], a['z']]).astype(np.float32)


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class JevSupervisor(Node):
    def __init__(self):
        super().__init__('vrx_jev_supervisor')
        P = {'enable': True, 'model': 'jev-1.14', 'period_s': 1.0, 'timeout_s': 3.0,
             'cloud_topic': '/vrx/points_level',
             'min_z_m': -0.15, 'max_z_m': 2.5, 'min_r_m': 1.5, 'max_r_m': 25.0, 'front_half_deg': 30.0,
             'flip_rad': 0.5,
             # 추력 → 기대 속도 (term_project_script_1.m 의 Xu, Xuu)
             'Xu': 100.0, 'Xuu': 150.0, 'win_s': 10.0, 'sample_hz': 10.0, 'sign_deadband_N': 20.0,
             # 규칙 판정 (비교용 — 동작에는 안 씀)
             'rule_fx_N': 100.0, 'rule_eff': 0.3, 'rule_hold_s': 5.0, 'rule_loop_path_m': 4.0, 'rule_loop_ratio': 0.35,
             'log_dir': os.path.expanduser('~/capstone_ws/logs/jev')}
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in P}
        self.key = os.environ.get('OPENROUTER_API_KEY', '')
        self.online = bool(self.p['enable']) and bool(self.key)
        if self.online:
            import requests      # 시스템 python3-requests
            self.http = requests.Session()
        elif self.p['enable']:
            self.get_logger().warn('OPENROUTER_API_KEY 없음 — state 만 기록 (Jev 호출 안 함)')

        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
        sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Point, '/usv/state/position_ned', self.cb_pos, be)
        self.create_subscription(Float32, '/usv/state/heading', self.cb_hdg, be)
        self.create_subscription(Point, '/usv/state/goal_ned', self.cb_goal, be)
        self.create_subscription(OperationMode, '/fmu/out/operation_mode', self.cb_mode, be)
        self.create_subscription(Int32, '/rw_front/phase', self.cb_phase, 10)
        self.create_subscription(Twist, '/kaboat/vfh/command', self.cb_cmd, 10)
        self.create_subscription(Bool, '/kaboat/vfh/oa_flag', self.cb_flag, 10)
        self.create_subscription(PointCloud2, self.p['cloud_topic'], self.cb_cloud, sensor)
        self.F = {'left': 0.0, 'right': 0.0, 'bow': 0.0}
        for s in self.F:
            self.create_subscription(Float64, f'/wamv/thrusters/{s}/thrust',
                                     lambda m, s=s: self.F.__setitem__(s, float(m.data)), be)
        self.trap = None     # 시험 주입기(vrx_trap_injector) 단계 — 없으면 빈칸
        self.create_subscription(Int32, '/trap/state', lambda m: setattr(self, 'trap', int(m.data)), 10)
        self.recov = None    # vrx_rw_front 회복 상태 [state, level, ...] (v3, 2026-12-02)
        self.create_subscription(Float32MultiArray, '/rw_front/recover',
                                 lambda m: setattr(self, 'recov', (list(m.data), time.monotonic())), 10)
        self.pub = self.create_publisher(Float32MultiArray, '/jev/advice', 10)
        self.pub_json = self.create_publisher(String, '/jev/advice_json', 10)

        self.pos = self.hdg = self.goal = self.mode = self.phase = None
        self.yaw_cmd = None
        self.u_cmd = None
        self.oa_flag = False
        self.cloud = None
        self.t_mode = time.monotonic()
        self.t_phase = time.monotonic()
        self.samp = deque()          # 10 Hz (t, n, e, FL, FR, FB)
        self.yaw_hist = deque()      # 1 Hz 샘플한 yaw 명령 (t, yaw)
        self.rule_since = None
        self.busy = threading.Lock()
        self.n_calls = 0
        self.cost = 0.0

        os.makedirs(self.p['log_dir'], exist_ok=True)
        path = os.path.join(self.p['log_dir'], time.strftime('jev_%Y%m%d_%H%M%S.csv'))
        self.f = open(path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t_wall', 'mode', 'phase', 'n', 'e', 'hdg_deg', 'speed', 'net_10s', 'path_10s',
                         'goal_dist', 'flips_30s', 'front_r', 'front_brg', 'any_r', 'any_brg', 'oa_flag',
                         'fx_mean', 'fy_mean', 'fx_abs_mean', 'fx_flips', 'u_exp', 'eff', 'rule_stuck', 'rule_loop',
                         'http', 'latency_ms', 'stuck_p', 'loop_p', 'action', 'action_conf', 'action_probs',
                         'risk_score', 'risk_conf', 'risk_probs', 'cost', 'err', 'trap', 'rec_state', 'rec_level'])
        self.f.flush()
        self.create_timer(1.0 / float(self.p['sample_hz']), self.sample)
        self.create_timer(float(self.p['period_s']), self.tick)
        self.get_logger().info(f"관찰 모드 v2 (추력 특징) — model {self.p['model']}, "
                               f"{'온라인' if self.online else '오프라인(state 만)'}, 기록 {path}")

    # ── 콜백 ───────────────────────────────────────────────────────────
    def cb_pos(self, m):
        self.pos = (m.x, m.y)

    def cb_hdg(self, m):
        self.hdg = float(m.data)

    def cb_goal(self, m):
        self.goal = (m.x, m.y)

    def cb_mode(self, m):
        new = int(round(m.operation_mode))
        if new != self.mode:
            self.mode, self.t_mode = new, time.monotonic()
            self.samp.clear()
            self.yaw_hist.clear()
            self.rule_since = None

    def cb_phase(self, m):
        if self.phase != int(m.data):
            self.t_phase = time.monotonic()
        self.phase = int(m.data)

    def cb_cmd(self, m):
        self.u_cmd, self.yaw_cmd = float(m.linear.x), float(m.angular.z)

    def cb_flag(self, m):
        self.oa_flag = bool(m.data)

    def cb_cloud(self, m):
        self.cloud = m       # tick 에서만 처리 (1 Hz)

    def sample(self):
        if self.pos is None:
            return
        t = time.monotonic()
        self.samp.append((t, self.pos[0], self.pos[1], self.F['left'], self.F['right'], self.F['bow']))
        while self.samp and t - self.samp[0][0] > self.p['win_s'] + 0.05:
            self.samp.popleft()

    # ── 상태 만들기 ────────────────────────────────────────────────────
    def _nearest(self):
        if self.cloud is None:
            return None, None
        p = self.p
        xyz = parse_xyz(self.cloud)
        r = np.hypot(xyz[:, 0], xyz[:, 1])
        k = (np.isfinite(xyz).all(1) & (xyz[:, 2] >= p['min_z_m']) & (xyz[:, 2] <= p['max_z_m'])
             & (r > p['min_r_m']) & (r < p['max_r_m']))
        if not k.any():
            return None, None
        r, brg = r[k], np.degrees(np.arctan2(-xyz[k, 1], xyz[k, 0]))   # 우현 + (NED 규약)
        i = int(np.argmin(r))
        anyo = {'range_m': round(float(r[i]), 2), 'bearing_deg': round(float(brg[i]), 1)}
        f = np.abs(brg) <= p['front_half_deg']
        front = None
        if f.any():
            j = int(np.argmin(np.where(f, r, np.inf)))
            front = {'range_m': round(float(r[j]), 2), 'bearing_deg': round(float(brg[j]), 1)}
        return front, anyo

    def _u_exp(self, F):
        """정상상태 Xu·u + Xuu·u² = |F| 의 양의 근."""
        a, b = self.p['Xuu'], self.p['Xu']
        return (-b + math.sqrt(b * b + 4 * a * abs(F))) / (2 * a)

    def _thrust_motion(self):
        p = self.p
        if len(self.samp) < 0.8 * p['win_s'] * p['sample_hz']:
            return None, None
        S = np.array(self.samp)
        T = S[-1, 0] - S[0, 0]
        fx = S[:, 3] + S[:, 4]
        fy = S[:, 5]
        sg = np.sign(np.where(np.abs(fx) > p['sign_deadband_N'], fx, 0.0))
        sg = sg[sg != 0]
        flips = int((np.diff(sg) != 0).sum()) if len(sg) > 1 else 0
        net = float(math.hypot(S[-1, 1] - S[0, 1], S[-1, 2] - S[0, 2]))
        P1 = S[::int(p['sample_hz'])]                      # 1 Hz 로 솎아 경로 길이 (위치 잡음 누적 방지)
        path = float(np.hypot(np.diff(P1[:, 1]), np.diff(P1[:, 2])).sum())
        fx_mean = float(fx.mean())
        u_exp = self._u_exp(fx_mean)
        v = net / max(T, 1e-3)
        # 효율은 경로 속도 기준 — 맴돌기(움직이는데 제자리)는 효율이 높고 loop 로, 갇힘(못 움직임)만 효율이 낮게
        v_path = path / max(T, 1e-3)
        eff = v_path / u_exp if u_exp > 0.2 else None
        thrust = {'surge_mean_N': round(fx_mean, 1), 'surge_abs_mean_N': round(float(np.abs(fx).mean()), 1),
                  'sway_bow_mean_N': round(float(fy.mean()), 1), 'surge_sign_changes': flips,
                  'max_surge_N': 1000.0}
        motion = {'net_m': round(net, 2), 'path_m': round(path, 2), 'speed_mps': round(v, 2),
                  'expected_speed_mps': round(u_exp, 2), 'efficiency': None if eff is None else round(eff, 2)}
        return thrust, motion

    def _rules(self, th, mo):
        p = self.p
        if th is None:
            return 0, 0
        t = time.monotonic()
        push = abs(th['surge_mean_N']) > p['rule_fx_N'] and mo['efficiency'] is not None and mo['efficiency'] < p['rule_eff']
        if push:
            self.rule_since = self.rule_since or t
        else:
            self.rule_since = None
        stuck = int(self.rule_since is not None and t - self.rule_since >= p['rule_hold_s'])
        loop = int(self.mode != 2 and mo['path_m'] > p['rule_loop_path_m']
                   and mo['net_m'] < p['rule_loop_ratio'] * mo['path_m'])
        return stuck, loop

    def _state(self):
        t = time.monotonic()
        gd = None
        if self.pos is not None and self.goal is not None:
            gd = math.hypot(self.goal[0] - self.pos[0], self.goal[1] - self.pos[1])
        if self.yaw_cmd is not None and self.oa_flag:
            self.yaw_hist.append((t, self.yaw_cmd))
        while self.yaw_hist and t - self.yaw_hist[0][0] > 30.0:
            self.yaw_hist.popleft()
        ys = [y for _, y in self.yaw_hist]
        flips = sum(1 for a, b in zip(ys, ys[1:]) if abs(wrap(b - a)) > self.p['flip_rad'])
        th, mo = self._thrust_motion()
        front, anyo = self._nearest()
        r2 = lambda v: None if v is None else round(v, 2)
        st = {
            'mode': MODE_NAME.get(self.mode, str(self.mode)),
            'phase': PHASE_NAME.get(self.phase) if self.mode == 3 else None,
            'time_in_mode_s': round(t - self.t_mode, 1),
            'time_in_phase_s': round(t - self.t_phase, 1) if self.mode == 3 else None,
            'speed_mps': None if mo is None else mo['speed_mps'],
            'heading_deg': None if self.hdg is None else round(math.degrees(self.hdg), 1),
            'goal': {'distance_m': r2(gd)},
            'thrust_10s': th,
            'motion_10s': mo,
            'avoidance_active': self.oa_flag,
            'commanded_speed_mps': r2(self.u_cmd) if self.oa_flag else None,
            'yaw_cmd_flips_30s': flips,
            'nearest_front': front,
            'nearest_any': anyo,
        }
        if self.mode == 3:
            rs, lv = 'idle', 0
            if self.recov and t - self.recov[1] < 2.0 and len(self.recov[0]) >= 2:
                rs = {0: 'idle', 1: 'backing', 2: 'gap_turn', 3: 'forward_push'}.get(int(self.recov[0][0]), 'idle')
                lv = int(self.recov[0][1])
            st['recovery'] = {'state': rs, 'level': lv}
        return st, self._rules(th, mo)

    # ── 주기 ───────────────────────────────────────────────────────────
    def tick(self):
        if self.mode is None or self.mode < 0:
            return
        st, rules = self._state()
        if not self.online:
            self._record(st, rules, None, None, 'offline')
            return
        if st['thrust_10s'] is None:                       # 모드 바뀐 직후 10 s — 창이 안 찼음
            self._record(st, rules, None, None, 'warmup')
            return
        if not self.busy.acquire(blocking=False):
            self._record(st, rules, None, None, 'skip_busy')
            return
        threading.Thread(target=self._ask, args=(st, rules), daemon=True).start()

    def _ask(self, st, rules):
        try:
            qs = {'stuck': Q_STUCK, 'loop': Q_LOOP}
            if self.mode == 3:
                qs.update(action=Q_ACTION, risk=Q_RISK)
            t0 = time.monotonic()
            try:
                r = self.http.post(URL, timeout=float(self.p['timeout_s']),
                                   headers={'Authorization': f'Bearer {self.key}',
                                            'Content-Type': 'application/json'},
                                   json={'model': self.p['model'], 'state': st, 'questions': qs})
                ms = (time.monotonic() - t0) * 1000.0
                body = r.json() if r.headers.get('content-type', '').startswith('application/json') else {}
                if r.status_code != 200:
                    self._record(st, rules, None, (r.status_code, ms), json.dumps(body)[:200] or r.text[:200])
                    return
                self._record(st, rules, body, (r.status_code, ms), '')
            except Exception as e:      # 네트워크·타임아웃 — 관찰 모드라 기록만
                self._record(st, rules, None, (0, (time.monotonic() - t0) * 1000.0), f'{type(e).__name__}: {e}'[:200])
        finally:
            self.busy.release()

    def _record(self, st, rules, body, http, err):
        a = (body or {}).get('answers', {})
        stuck = a.get('stuck', {}).get('noul')
        loop = a.get('loop', {}).get('noul')
        act = a.get('action', {})
        risk = a.get('risk', {})
        cost = ((body or {}).get('usage') or {}).get('cost') or 0.0
        if body:
            self.n_calls += 1
            self.cost += cost
        ms = http[1] if http else float('nan')
        nan = float('nan')
        adv = Float32MultiArray()
        adv.data = [nan if stuck is None else float(stuck),
                    float(ACTIONS.index(act['choice'])) if act.get('choice') in ACTIONS else -1.0,
                    float(act.get('confidence', nan)), float(risk.get('score', nan)),
                    float(risk.get('confidence', nan)), float(ms), nan if loop is None else float(loop)]
        self.pub.publish(adv)
        self.pub_json.publish(String(data=json.dumps({'state': st, 'rules': rules, 'answers': a, 'err': err},
                                                     ensure_ascii=False)))
        pos = self.pos or (nan, nan)
        fr, an = st['nearest_front'] or {}, st['nearest_any'] or {}
        th, mo = st['thrust_10s'] or {}, st['motion_10s'] or {}
        self.w.writerow([f'{time.time():.3f}', st['mode'], st['phase'], f'{pos[0]:.2f}', f'{pos[1]:.2f}',
                         st['heading_deg'], st['speed_mps'], mo.get('net_m'), mo.get('path_m'),
                         st['goal']['distance_m'], st['yaw_cmd_flips_30s'],
                         fr.get('range_m'), fr.get('bearing_deg'), an.get('range_m'), an.get('bearing_deg'),
                         int(st['avoidance_active']),
                         th.get('surge_mean_N'), th.get('sway_bow_mean_N'), th.get('surge_abs_mean_N'),
                         th.get('surge_sign_changes'), mo.get('expected_speed_mps'), mo.get('efficiency'),
                         rules[0], rules[1],
                         http[0] if http else '', f'{ms:.0f}',
                         stuck, loop, act.get('choice'), act.get('confidence'), json.dumps(act.get('probabilities')),
                         risk.get('score'), risk.get('confidence'), json.dumps(risk.get('probabilities')),
                         cost, err, '' if self.trap is None else self.trap,
                         (st.get('recovery') or {}).get('state', ''), (st.get('recovery') or {}).get('level', '')])
        self.f.flush()
        if (stuck is not None and stuck >= 0.7) or (loop is not None and loop >= 0.7) or rules[0] or rules[1]:
            self.get_logger().info(f"[관찰] {st['mode']} stuck {stuck} loop {loop} | 규칙 stuck {rules[0]} loop {rules[1]} | "
                                   f"Fx {th.get('surge_mean_N')} N eff {mo.get('efficiency')} net {mo.get('net_m')}/"
                                   f"{mo.get('path_m')} m | action {act.get('choice')} — 동작에는 반영 안 함")

    def destroy_node(self):
        self.get_logger().info(f'Jev 호출 {self.n_calls}회, 비용 ${self.cost:.5f}')
        self.f.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    n = JevSupervisor()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
