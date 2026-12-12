import csv, glob, os, io, statistics as st, sys
L = os.path.expanduser('~/capstone_ws/logs/jev')
TH = 0.7
def load(f):
    txt = open(f, 'rb').read().replace(b'\x00', b'').decode('utf-8', 'replace')
    return list(csv.DictReader(io.StringIO(txt)))
def fl(x):
    try: return float(x)
    except: return None
def pos_rule(r, k): return r.get(k) in ('1', 'True', '1.0', 'true')
def pos_jev(r, k):
    v = fl(r.get(k)); return v is not None and v >= TH
def ok(r): return r.get('http') == '200' and fl(r.get('stuck_p')) is not None
def edges(rows, f):          # 오경보 '사건' 수: 꺼짐→켜짐 개수
    n = 0; prev = False
    for r in rows:
        c = f(r); n += (c and not prev); prev = c
    return n
out = {'trap': [], 'normal': [], 'api': []}
for f in sorted(glob.glob(L + '/*.csv')):
    R = load(f)
    if len(R) < 300: continue
    t = [fl(r['t_wall']) for r in R]
    if None in t: continue
    nok = sum(ok(r) for r in R)
    if nok < 0.5 * len(R): continue          # API 대부분 실패한 시행은 비교에서 뺌 (아래 가용성 표에만)
    name = os.path.basename(f)[4:-4]
    trap = 'trap' in R[0] and any(r.get('trap') in ('1', '2', '3') for r in R)
    lat = [fl(r['latency_ms']) for r in R if ok(r) and fl(r.get('latency_ms'))]
    out['api'].append((name, len(R), nok, st.median(lat) if lat else None, sorted(lat)[int(.95*len(lat))-1] if lat else None))
    if trap:
        for lab, code, kr, kj in (('갇힘(push)', '1', 'rule_stuck', 'stuck_p'), ('맴돌기(wiggle)', '3', 'rule_loop', 'loop_p')):
            idx = [i for i, r in enumerate(R) if r.get('trap') == code]
            if not idx: continue
            i0, i1 = idx[0], idx[-1]
            t0 = t[i0]; win = range(i0, min(len(R), i1 + 6))      # 끝나고 5 s 여유
            def first(fn):
                for i in win:
                    if fn(R[i]): return t[i] - t0
                return None
            dr = first(lambda r: pos_rule(r, kr)); dj = first(lambda r: ok(r) and pos_jev(r, kj))
            cov_r = sum(pos_rule(R[i], kr) for i in idx) / len(idx)
            okn = [i for i in idx if ok(R[i])]
            cov_j = sum(pos_jev(R[i], kj) for i in okn) / max(1, len(okn))
            out['trap'].append((name, lab, t[i1]-t0+1, dr, dj, cov_r, cov_j))
        # trap 밖 구간의 오경보
        Rn = [r for r in R if r.get('trap') not in ('1', '2', '3')]
    else:
        Rn = R
    if len(set(r['mode'] for r in Rn)) >= 4 or not trap:
        Ro = [r for r in Rn if ok(r)]
        hrs = len(Ro) / 3600
        per = {}
        for m in sorted(set(r['mode'] for r in Ro)):
            Rm = [r for r in Ro if r['mode'] == m]
            per[m] = (len(Rm), edges(Rm, lambda r: pos_rule(r, 'rule_stuck')), edges(Rm, lambda r: pos_jev(r, 'stuck_p')),
                      edges(Rm, lambda r: pos_rule(r, 'rule_loop')), edges(Rm, lambda r: pos_jev(r, 'loop_p')))
        out['normal'].append((name, trap, len(Ro), per))
import json; print(json.dumps(out, ensure_ascii=False, default=str))
