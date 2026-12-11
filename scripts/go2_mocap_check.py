"""Mocap quality check on the newest 20 s of a recording. Run on the robot (same CLOCK_MONOTONIC as the recorder). Exit 0 = PASS."""
import json, os, sys, time
MAXGAP = float(os.getenv('MOCAP_MAX_GAP', '.1'))
try:
    t = [json.loads(l)['monotonic_s'] for l in open(sys.argv[1] + '/mocap.jsonl') if '"mocap_pose"' in l and l.endswith('}\n')]
except OSError:
    t = []
if len(t) < 2:
    print('no mocap poses yet: FAIL'); sys.exit(1)
live = '--file' not in sys.argv
age = time.monotonic() - t[-1] if live else 0.
t = [x for x in t if x >= t[-1] - 20]; d = [b - a for a, b in zip(t, t[1:])]
span = t[-1] - t[0]; hz = len(d) / span if span > 0 else 0.; g = max(d) if d else 9.; n = sum(x > .05 for x in d)
ok = hz >= 100 and g < MAXGAP and span >= 15 and age < 5
why = '' if ok else ' (' + ', '.join(m for c, m in ((hz < 100, 'rate<100Hz'), (g >= MAXGAP, f'gap>={MAXGAP * 1000:.0f}ms'), (span < 15, 'need 15s of data'), (age >= 5, 'recorder stale')) if c) + ')'
print(f'{hz:.1f} Hz, max gap {g * 1000:.0f} ms, gaps>50ms {n}, span {span:.0f}s, age {age:.1f}s: ' + ('PASS' if ok else 'FAIL' + why))
sys.exit(0 if ok else 1)
