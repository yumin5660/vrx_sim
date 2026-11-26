"""eval_obs.py LABEL DIR — 장애물 구간 판정: 경계 이탈, 접촉 여유, 진입·종료 게이트, 시간, 회피 모드 비율."""
import math, re, sys
import numpy as np

lab, S = sys.argv[1], sys.argv[2]
d = np.genfromtxt(f'{S}/track_{lab}.csv', delimiter=',', names=True)
t, E, N, yaw = d['t'], d['E'], d['N'], d['yaw_enu']
HB, HL = 1.23, 2.45                                    # 선체 반폭, 반길이

# 물체 (동, 북, 반지름) — make_haeyang_world.py
pts = [(-42, 7, .75)]                                  # 노랑 탐색 부표 (경로 근처라 넣음)
pts += [(x, y, .9) for x, y in [(-34.5, -12), (-43.5, -42), (-52.5, -12), (-61.5, -42), (-32.3, -26),
                                (-32.3, -40), (-48, -44.8), (-57, -10.2), (-66, -14)]]
pts += [(x, y, .6) for x, y in [(-38, -8.6), (-57, -45.4), (-66, -8.6)]]
gate_b = [(-30, -10, .75, '진입 빨강'), (-30, -20, .75, '진입 초록'), (-70, -34, .75, '종료 빨강'), (-70, -44, .75, '종료 초록')]
pts += [(x, y, r) for x, y, r, _ in gate_b]
B = [(-34.5, -33.5, 91.2, 22.0), (-43.5, -20.5, 88.6, 22.0), (-52.5, -33.5, 91.6, 22.0), (-61.5, -20.5, 88.8, 22.0)]
for x, y, yw, L in B:                                  # 차단벽: 0.25 m 간격 점 (반두께 0.3), 끝 펜더 1.2
    a = math.radians(yw); dx, dy = math.cos(a) * L / 2, math.sin(a) * L / 2
    for s in np.linspace(0, 1, 90):
        pts.append((x - dx + 2 * dx * s, y - dy + 2 * dy * s, .3))
    pts += [(x - dx, y - dy, 1.2), (x + dx, y + dy, 1.2)]
P = np.array(pts)

# 선체를 길이 방향 5 점 + 반폭 원으로 근사 (yaw 는 ENU)
off = np.linspace(-HL + HB, HL - HB, 5)
cx = E[:, None] + np.cos(yaw)[:, None] * off[None, :]
cy = N[:, None] + np.sin(yaw)[:, None] * off[None, :]
dmin = np.full(len(t), np.inf); who = np.zeros(len(t), int)
for j, (x, y, r) in enumerate(P):
    dd = (np.hypot(cx - x, cy - y) - r - HB).min(axis=1)
    m = dd < dmin; dmin[m] = dd[m]; who[m] = j
k = int(np.argmin(dmin))
print(f'=== {lab} ===  기록 {t[-1]:.0f} s, 끝 위치 동 {E[-1]:.1f} 북 {N[-1]:.1f}')
print(f'  최소 여유 (선체 옆면 ↔ 물체 표면) {dmin[k]:+.2f} m  @ t={t[k]:.0f}s 동 {E[k]:.1f} 북 {N[k]:.1f}, '
      f'물체 ({P[who[k],0]:.1f}, {P[who[k],1]:.1f})')
print(f'  접촉(여유 < 0) 시간 {np.sum(dmin < 0) * np.median(np.diff(t)):.1f} s, 접촉 구간 수 {int(np.sum(np.diff((dmin < 0).astype(int)) == 1) + (dmin[0] < 0))}')

# 경계: 진입 게이트를 지난 뒤 ~ 종료 게이트 전까지 선체 중심이 사각형 밖이면 이탈
inside = (E < -30) & (E > -70)
out_ns = inside & ((N > -8) | (N < -46))
print(f'  가상경계선(북 -46 ~ -8) 이탈: {"있음 " + str(np.sum(out_ns)) + " 샘플" if out_ns.any() else "없음"}')

def cross(xline, lo, hi, name):
    k = np.where((E[:-1] > xline) & (E[1:] <= xline))[0]
    if len(k) == 0:
        print(f'  {name} (동 {xline}) : 선을 넘지 않음'); return
    k = k[0]; a = (xline - E[k]) / (E[k + 1] - E[k]); n = N[k] + a * (N[k + 1] - N[k])
    ok = lo + .75 + HB < n < hi - .75 - HB
    print(f'  {name} (동 {xline}) : 북 {n:.2f} 에서 통과 (부표 {lo}·{hi}) → {"사이로 통과, 여유 OK" if ok else ("사이지만 부표에 닿을 거리" if lo < n < hi else "게이트 밖")}'
          f'  [초록까지 {n - lo - .75 - HB:+.2f}, 빨강까지 {hi - n - .75 - HB:+.2f} m]  t={t[k]:.0f}s')
cross(-30, -20, -10, '진입 게이트')
cross(-70, -44, -34, '종료 게이트')

log = open(f'{S}/kaboat_{lab}.log', encoding='utf-8', errors='ignore').read()
modes = re.findall(r'collision_avoidance_node_livox\]: ([A-Za-z][^|\n\[]*?)\s*\|', log)
if modes:
    from collections import Counter
    c = Counter(m.split('(')[0].split('—')[0].strip() for m in modes)
    print('  충돌회피 노드 상태 빈도:', ', '.join(f'{k} {v}' for k, v in c.most_common(6)))
