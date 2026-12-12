import csv, os, io
L = os.path.expanduser('~/capstone_ws/logs/jev'); TH=.7
def load(f): return list(csv.DictReader(io.StringIO(open(f,'rb').read().replace(b'\x00',b'').decode('utf-8','replace'))))
def fl(x):
    try: return float(x)
    except: return None
# (파일, 시작 오프셋 s, 끝 오프셋 s, 이름)
EV = [('20261201_215438', 440, 1600, 'trap 뒤 장애물에 끼임'), ('20261202_224440', 430, 475, '장애물 펜더에 끼임'),
      ('20261204_233627', 450, 480, 'M14 DP2 부표에 끼임'), ('20261206_152335', 30, 760, 'M19 게이트 부표 충돌'),
      ('20261211_172108', 250, 1100, 'M19 탐색 중 도크 벽')]
for f, a, b, nm in EV:
    R = load(f'{L}/jev_{f}.csv'); t0 = fl(R[0]['t_wall'])
    S = [r for r in R if a <= fl(r['t_wall'])-t0 <= b]
    fr = next((fl(r['t_wall'])-t0 for r in S if r.get('rule_stuck') in ('1','True','1.0')), None)
    fj = next((fl(r['t_wall'])-t0 for r in S if r.get('http')=='200' and (fl(r.get('stuck_p')) or 0)>=TH), None)
    print(f, nm, 'rule', fr, 'jev', fj, 'diff(jev-rule)', None if fr is None or fj is None else round(fj-fr,1))
# 오경보 사건 길이 합계 (DP·도킹 도착 제동)
FA = [('20261201_215438',70,90),('20261202_224440',70,110),('20261204_215649',70,90),('20261204_222131',70,115),('20261204_223541',70,80)]
for f,a,b in FA:
    R = load(f'{L}/jev_{f}.csv'); t0 = fl(R[0]['t_wall']); S=[r for r in R if a<=fl(r['t_wall'])-t0<=b]
    print('FA', f, 'rule s', sum(r.get('rule_stuck') in ('1','True','1.0') for r in S), 'jev s', sum(r.get('http')=='200' and (fl(r.get('stuck_p')) or 0)>=TH for r in S))
