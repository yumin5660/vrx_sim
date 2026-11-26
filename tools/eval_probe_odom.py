"""eval_probe_odom.py PREFIX — odom_probe.py 결과에서 끊김·점프가 어디서 생기는지 본다 (2026-11-26)"""
import sys
import numpy as np

pre = sys.argv[1]
L = lambda s: np.genfromtxt(f'{pre}_{s}.csv', delimiter=',', names=True)
gz, ros, clk = L('gz'), L('ros'), L('clock')


def report(name, d):
    w, st, x, y = d['wall'], d['stamp'], d['x'], d['y']
    dst, dw = np.diff(st), np.diff(w)
    step = np.hypot(np.diff(x), np.diff(y))
    print(f'== {name}: {len(w)} 건, 벽시계 {w[0]:.1f}~{w[-1]:.1f} s, sim {st[0]:.1f}~{st[-1]:.1f}')
    print(f'   stamp 간격 중앙 {np.median(dst):.3f} s, 최대 {dst.max():.2f} s, > 0.25 s 인 곳 {np.sum(dst > 0.25)} 번')
    print(f'   벽시계 간격 중앙 {np.median(dw):.3f} s, 최대 {dw.max():.2f} s, > 0.5 s 인 곳 {np.sum(dw > 0.5)} 번')
    big = np.flatnonzero(dw > 0.5)
    for k in big[:10]:
        print(f'     벽 {w[k]:7.1f} → {w[k+1]:7.1f} (Δ{dw[k]:.2f} s)  stamp Δ{dst[k]:.2f} s  이동 {step[k]:.2f} m')
    jump = np.flatnonzero(step > 0.5)
    print(f'   한 메시지 사이 0.5 m 넘게 이동 {len(jump)} 번: ' +
          ', '.join(f'벽 {w[k+1]:.1f} (stamp Δ{dst[k]:.2f}, {step[k]:.2f} m)' for k in jump[:8]))
    return big


bg = report('Gazebo 쪽 /model/wamv/odometry', gz)
br = report('ROS 쪽 ground_truth_odometry', ros)
w, s = clk['wall'], clk['sim']
rtf = np.diff(s) / np.diff(w)
print(f'== /clock: RTF 중앙 {np.median(rtf):.2f}, 벽시계 간격 > 0.5 s {np.sum(np.diff(w) > 0.5)} 번, '
      f'sim 이 0.5 s 넘게 한 번에 뛴 곳 {np.sum(np.diff(s) > 0.5)} 번')
for k in np.flatnonzero(np.diff(w) > 0.5)[:10]:
    print(f'     벽 {w[k]:7.1f} → {w[k+1]:7.1f}  sim Δ{s[k+1]-s[k]:.2f}')
# 브리지 지연: 같은 stamp 가 gz 와 ros 에 도착한 벽시계 차이
gi = {round(a, 1): b for a, b in zip(gz['stamp'], gz['wall'])}
lat = np.array([wr - gi[round(st, 1)] for st, wr in zip(ros['stamp'], ros['wall']) if round(st, 1) in gi])
print(f'== 브리지 지연 (ROS 도착 − gz 도착): 중앙 {np.median(lat)*1000:.0f} ms, 95% {np.percentile(lat, 95)*1000:.0f} ms, '
      f'최대 {lat.max()*1000:.0f} ms, > 0.5 s {np.sum(lat > 0.5)} 건')
