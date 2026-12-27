#!/usr/bin/env python3
"""Medians of a log written by phone_series.sh: summarize.py <log>."""
import re
import statistics
import sys

runs = {}
for block in re.split(r'^== ', open(sys.argv[1]).read(), flags=re.M)[1:]:
    head = re.match(r'name=(\S+) off=(\d) run=(\d+)', block)
    if not head:
        continue
    name, off = head[1], int(head[2])
    v = {}
    batt = re.findall(r'batt=(\d+) status=(\d+)', block)
    v['batt'] = int(batt[0][0]) / 10
    v['status_after'] = int(batt[-1][1])
    for key, pattern in (
            ('wall', r'RESULT.* wall=([\d.]+)'), ('solve', r'RESULT.* solve=([\d.]+)'),
            ('iters', r'RESULT.* iters=(\d+)'), ('final', r'RESULT.* final=(\S+)'),
            ('two_view', r'STAGE two_view ([\d.]+)'),
            ('global', r'STAGE global_estimate ([\d.]+)'),
            ('ba_est', r'INFO estimate.* ba_s=([\d.]+)'),
            ('final_ba', r'STAGE final_ba ([\d.]+)'), ('total', r'^TOTAL ([\d.]+)'),
            ('views', r'EVAL views=(\d+)'), ('reproj', r'EVAL views=.* reproj=([\d.]+)')):
        m = re.search(pattern, block, flags=re.M)
        if m:
            v[key] = float(m[1])
    runs.setdefault((name, off), []).append(v)


def med(name, off, key):
    values = [r[key] for r in runs.get((name, off), []) if key in r]
    return statistics.median(values) if values else float('nan')


names = list(dict.fromkeys(n for n, _ in runs))
for name in names:
    on, off = runs.get((name, 0), []), runs.get((name, 1), [])
    temps = [r['batt'] for r in on + off]
    info = 'n=%d/%d batt=%.1f-%.1f max_status=%d' % (
        len(on), len(off), min(temps), max(temps),
        max(r['status_after'] for r in on + off))
    if any('total' in r for r in on):
        print(name, info)
        for key in ('total', 'two_view', 'global', 'ba_est', 'final_ba', 'views', 'reproj'):
            a, b = med(name, 0, key), med(name, 1, key)
            print('  %-9s on=%.4f off=%.4f off/on=%.3f' % (key, a, b, b / a))
    else:
        a, b = med(name, 0, 'solve'), med(name, 1, 'solve')
        w0, w1 = med(name, 0, 'wall'), med(name, 1, 'wall')
        f0, f1 = med(name, 0, 'final'), med(name, 1, 'final')
        print('%-24s solve on=%.4f off=%.4f x%.2f | wall on=%.4f off=%.4f x%.2f | '
              'iters %d/%d final_rel=%.1e | %s' %
              (name, a, b, b / a, w0, w1, w1 / w0, med(name, 0, 'iters'),
               med(name, 1, 'iters'), abs(f0 - f1) / max(abs(f1), 1e-300), info))
