import sys
import numpy as np
d = np.genfromtxt(sys.argv[1], delimiter=',', names=True, dtype=None, encoding='utf-8')
MIN = 4                                    # buoy cluster_min_points
for lo, hi in [(0, 8), (8, 12), (12, 15)]:
    m = (d['range'] >= lo) & (d['range'] < hi)
    if not m.any():
        continue
    f, a = d['n_fixed'][m], d['n_adapt'][m]
    print(f'거리 {lo:>2}~{hi:<2} m  (부표·스캔 {m.sum():4d}) | 고정 띠: 빠짐 {100 * np.mean(f < MIN):5.1f}%  중앙값 {np.median(f):4.0f}점 '
          f'| 적응 띠: 빠짐 {100 * np.mean(a < MIN):5.1f}%  중앙값 {np.median(a):4.0f}점')
m = d['range'] < 15
f, a = d['n_fixed'][m], d['n_adapt'][m]
print(f'전체 15 m 이내 : 고정 빠짐 {100 * np.mean(f < MIN):.1f}%  /  적응 빠짐 {100 * np.mean(a < MIN):.1f}%')
# 롤·피치가 클 때
tilt = np.hypot(d['roll'], d['pitch'])
for th in [2, 3]:
    k = m & (tilt > th)
    if k.any():
        print(f'  기울기 > {th}° 인 스캔만 ({k.sum()}): 고정 빠짐 {100 * np.mean(d["n_fixed"][k] < MIN):.1f}%  /  '
              f'적응 빠짐 {100 * np.mean(d["n_adapt"][k] < MIN):.1f}%')
# 부표별 깜빡임 횟수 (보이다 → 안 보이다 전환)
for col in ['n_fixed', 'n_adapt']:
    flips = 0
    for b in np.unique(d['buoy']):
        s = d[col][(d['buoy'] == b) & m] >= MIN
        flips += int(np.sum(s[1:] != s[:-1]))
    print(f'  {col}: 부표 들락날락 전환 합계 {flips} 회')
