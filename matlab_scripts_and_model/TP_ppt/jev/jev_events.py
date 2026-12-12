import csv, glob, os, io, datetime as dt
L = os.path.expanduser('~/capstone_ws/logs/jev'); TH = .7
def load(f):
    return list(csv.DictReader(io.StringIO(open(f,'rb').read().replace(b'\x00',b'').decode('utf-8','replace'))))
def fl(x):
    try: return float(x)
    except: return None
for f in sorted(glob.glob(L+'/*.csv')):
    R = load(f)
    if len(R) < 300 or sum(r.get('http')=='200' for r in R) < .5*len(R): continue
    ver = {27:'v1',36:'v2',37:'v2',39:'v3'}.get(len(R[0]), len(R[0]))
    t0 = fl(R[0]['t_wall'])
    on = None
    for i, r in enumerate(R + [{}]):
        a = r.get('rule_stuck') in ('1','True','1.0') or ((fl(r.get('stuck_p')) or 0) >= TH and r.get('http')=='200') \
            or r.get('rule_loop') in ('1','True','1.0') or ((fl(r.get('loop_p')) or 0) >= TH and r.get('http')=='200')
        if r.get('trap') in ('1','2','3'): a = False
        if a and on is None: on = i
        if not a and on is not None:
            S = R[on:i]
            rs = sum(x.get('rule_stuck') in ('1','True','1.0') for x in S); js = sum((fl(x.get('stuck_p')) or 0)>=TH for x in S)
            rl = sum(x.get('rule_loop') in ('1','True','1.0') for x in S); jl = sum((fl(x.get('loop_p')) or 0)>=TH for x in S)
            sp = max(fl(x['speed']) or 0 for x in S); fx = sum(fl(x.get('fx_mean')) or 0 for x in S)/len(S)
            ef = [fl(x.get('eff')) for x in S if fl(x.get('eff')) is not None]
            fr = min((fl(x.get('front_r')) or 99) for x in S); ar = min((fl(x.get('any_r')) or 99) for x in S)
            ts = dt.datetime.fromtimestamp(fl(S[0]['t_wall'])).strftime('%H:%M:%S')
            print(f"{os.path.basename(f)[4:-4]} {ver} {ts} +{fl(S[0]['t_wall'])-t0:6.0f}s {S[0]['mode']:16s} len {len(S):3d} | rule_s {rs:3d} jev_s {js:3d} rule_l {rl} jev_l {jl} | vmax {sp:.2f} fx {fx:6.0f} eff {min(ef) if ef else float('nan'):.2f} front {fr:.1f} any {ar:.1f}")
            on = None
