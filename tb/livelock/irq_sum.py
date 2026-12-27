#!/usr/bin/python3
"""Sum the IRQCHK/IRQP lines of irq.sh and require every check to have run."""
import sys, collections
tot = collections.Counter()
periods = collections.Counter()
i1_max = 0
slack = None
runs = 0
for line in open(sys.argv[1]):
    f = line.split()
    if len(f) < 3:
        continue
    if f[2] == 'IRQCHK':
        runs += 1
        kv = dict(x.split('=') for x in f[3:])
        for k in ('traps', 'i1', 'i1_skipped', 'i1_at', 'i2', 'i2_skipped', 'i2_at', 'i3', 'within', 'fails'):
            tot[k] += int(kv[k])
        i1_max = max(i1_max, int(kv['i1_max']))
        if int(kv['i2']):
            s = int(kv['i2_slack_min'])
            slack = s if slack is None else min(slack, s)
    elif f[2] == 'IRQP':
        periods[int(f[3])] += int(f[4])
print('runs=%d traps=%d I1 checked=%d skipped=%d max=%d at bound=%d | I2 checked=%d skipped=%d min slack=%s at bound=%d | I3 checked=%d within bound=%d | fails=%d'
      % (runs, tot['traps'], tot['i1'], tot['i1_skipped'], i1_max, tot['i1_at'], tot['i2'], tot['i2_skipped'], slack,
         tot['i2_at'], tot['i3'], tot['within'], tot['fails']))
if periods:
    edges = [0, 20, 25, 30, 35, 40, 45, 50, 60, 80, 120, 1 << 30]
    hist = ['%d-%d:%d' % (a, b - 1, sum(c for p, c in periods.items() if a <= p < b))
            for a, b in zip(edges, edges[1:])]
    print('trap periods (cycles): min=%d max=%d  %s' % (min(periods), max(periods), ' '.join(hist)))
ok = tot['i1_at'] > 0 and tot['i2_at'] > 0 and tot['i3'] > 0 and tot['within'] > 0 and tot['fails'] == 0
if not ok:
    print('FAIL: a check never ran, or a check failed')
sys.exit(0 if ok else 1)
