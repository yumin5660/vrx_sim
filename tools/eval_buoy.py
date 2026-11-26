"""eval_buoy.py LABEL — 게이트 통과 판정 + 인지 끊김 지표."""
import math, re, sys
import numpy as np

S = sys.argv[2] if len(sys.argv) > 2 else '.'
lab = sys.argv[1]
d = np.genfromtxt(f'{S}/track_{lab}.csv', delimiter=',', names=True)
E, N, roll, pitch = d['E'], d['N'], np.degrees(d['roll']), np.degrees(d['pitch'])
GATES = [(-26.0, 4.5, 0.0), (-20.5, 4.0, 2.6), (-15.0, 4.0, 2.6), (-9.5, 4.0, 0.0), (-4.0, 4.0, -2.6), (1.5, 4.5, -2.6)]
R_BUOY, HALF_B = 0.75, 1.23

print(f'=== {lab} ===  기록 {d["t"][-1]:.0f} s, 롤 ±{np.abs(roll).max():.1f}° (표준편차 {roll.std():.2f}), '
      f'피치 ±{np.abs(pitch).max():.1f}° (표준편차 {pitch.std():.2f})')
ok = 0
for i, (gy, hw, cx) in enumerate(GATES, 1):
    k = np.where((N[:-1] < gy) & (N[1:] >= gy))[0]
    if len(k) == 0:
        print(f'  게이트{i} (북 {gy:+.1f}) : 선을 넘지 않음'); continue
    k = k[0]; a = (gy - N[k]) / (N[k + 1] - N[k]); e = E[k] + a * (E[k + 1] - E[k])
    red, grn = cx + hw, cx - hw
    inside = grn + R_BUOY < e < red - R_BUOY
    clr = min(red - e, e - grn) - R_BUOY - HALF_B          # 선체 옆면 ↔ 부표 표면
    ok += inside and clr > 0
    print(f'  게이트{i} (북 {gy:+.1f}) : 통과 동 {e:+.2f} (중심 {cx:+.1f}, 오차 {e - cx:+.2f}) '
          f'{"통과" if inside else "벗어남"}  선체 여유 {clr:+.2f} m')
print(f'  → 접촉 없이 통과 {ok}/6')

# 인지 끊김: 게이트 구간(북 -30 ~ +2)에서 부표 노드 상태 줄
log = open(f'{S}/kaboat_{lab}.log', encoding='utf-8', errors='ignore').read()
st = re.findall(r'\]: (gate|hold|stop|search)\s+\| clusters=(\d+) tracks R(\d+)/G(\d+)', log)
st = [(s, int(c), int(r), int(g)) for s, c, r, g in st]
# 출발 전(정지) 줄은 빼기 어려우니 'stop' 앞뒤를 잘라 주행 구간만 본다
run = [x for x in st if x[0] != 'stop']
if run:
    n = len(run)
    no_gate = sum(1 for x in run if x[0] != 'gate')
    lost = sum(1 for x in run if x[2] == 0 or x[3] == 0)
    flips = sum(1 for a, b in zip(run, run[1:]) if a[0] != b[0])
    print(f'  부표 노드 1 Hz 상태줄 {n} 개: 게이트 못 잡음 {no_gate} ({100 * no_gate / n:.0f}%), '
          f'빨강·초록 중 하나 0 개 {lost} ({100 * lost / n:.0f}%), 상태 전환 {flips} 회')
if 'n_roi' in d.dtype.names and (d['n_roi'] >= 0).any():
    m = d['n_roi'][d['n_roi'] >= 0]
    print(f'  ROI 점 수/스캔: 중앙값 {np.median(m):.0f}, 최소 {m.min():.0f}')
