#!/usr/bin/env python3
"""Summarize results.csv: success rate and mean router time per map/variant/robot count; PASS/FAIL."""
import csv, sys
from collections import defaultdict
rows = list(csv.DictReader(open(sys.argv[1])))
if not rows:
    print('[demo] no results'); print('[demo] RESULT: FAIL'); sys.exit(1)
agg = defaultdict(list)
for r in rows:
    agg[(r['map'], r['variant'], int(r['robots']))].append(r)
maps = sorted({k[0] for k in agg}, key=lambda m: [r['map'] for r in rows].index(m))
ok = True
for m in maps:
    variants = []
    for r in rows:
        if r['map'] == m and r['variant'] not in variants:
            variants.append(r['variant'])
    counts = sorted({k[2] for k in agg if k[0] == m})
    print('\n[demo] map %s: solved %% (mean router ms over solved)' % m)
    print('  %-8s' % 'robots' + ''.join('%22s' % v for v in variants))
    tot = defaultdict(lambda: [0, 0])
    for n in counts:
        line = '  %-8d' % n
        for v in variants:
            rs = agg.get((m, v, n), [])
            s = [r for r in rs if r['success'] == '1']
            t = [float(r['router_ms']) for r in s if r['router_ms'] not in ('', 'None')]
            tot[v][0] += len(s); tot[v][1] += len(rs)
            line += '%22s' % ('%5.1f%% (%6.0f ms)' % (100.0 * len(s) / len(rs), sum(t) / len(t) if t else float('nan')) if rs else '-')
        print(line)
    print('  %-8s' % 'total' + ''.join('%22s' % ('%d/%d' % tuple(tot[v])) for v in variants))
    if 'full' in tot:
        best_other = max([tot[v][0] for v in variants if v != 'full'] or [0])
        if tot['full'][0] < best_other:
            print('[demo] note: MRRP (full) solved fewer than a baseline on %s' % m)
            ok = False
        if tot['full'][0] == 0:
            ok = False
print('\n[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
