#!/usr/bin/env python3
"""Compare the Rust engine (aes-hydrant-cli ref) with the web app reference (ref/appref.mjs output). Exact match on every field
except timings; prints one line per drawing.  python3 tools/compare.py REF.jsonl [--furn] FILE..."""
import json, subprocess, sys, os
ref_path = sys.argv[1]; furn = '--furn' in sys.argv; shift = '--shift' in sys.argv; files = [a for a in sys.argv[2:] if not a.startswith('--')]
ref = {}
for line in open(ref_path):
    if not line.startswith('{'): continue
    o = json.loads(line); ref[o['file']] = o
cli = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'target', 'release', 'aes-hydrant-cli')
bad = 0
def strip(o):
    o = dict(o); o.pop('ms', None)
    if 'cov' in o and o['cov']: o['cov'] = {k: v for k, v in o['cov'].items() if k != 'ms'}
    return o
def diff(a, b, path=''):
    out = []
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            if k not in a or k not in b: out.append(path + k + ' missing in ' + ('js' if k not in a else 'rust'))
            else: out += diff(a[k], b[k], path + k + '.')
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b): out.append(path + 'len %d vs %d' % (len(a), len(b)))
        else:
            for i, (x, y) in enumerate(zip(a, b)): out += diff(x, y, path + str(i) + '.')
    elif isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool):
        if abs(a - b) > 1e-9 * max(1, abs(a)): out.append(path[:-1] + ': js %r rust %r' % (a, b))
    elif a != b: out.append(path[:-1] + ': js %r rust %r' % (a, b))
    return out
tj = tr = 0
for f in files:
    name = os.path.basename(f); r = subprocess.run([cli, 'ref'] + (['--furn'] if furn else []) + (['--shift'] if shift else []) + [f], capture_output=True, text=True)
    try: o = json.loads(r.stdout.strip().splitlines()[-1])
    except Exception: print('FAIL ', name, r.stdout[:200], r.stderr[:300]); bad += 1; continue
    j = ref.get(name)
    if not j: print('NOREF', name); continue
    d = diff(strip(j), strip(o))
    jt = j['ms']['read'] + j['ms']['detect'] + (j.get('cov') or {}).get('ms', 0); rt = o['ms']['read'] + o['ms']['detect'] + (o.get('cov') or {}).get('ms', 0); tj += jt; tr += rt
    if d: bad += 1; print('DIFF ', name[:48].ljust(49), '; '.join(d[:6]), '...' if len(d) > 6 else '')
    else: print('same ', name[:48].ljust(49), 'segs', o['segs'], 'walls', o['wallSegs'], 'doors', o['doors'], 'cover', (o.get('cov') or {}).get('pct'), '%%  js %d ms, rust %d ms' % (jt, rt))
print(('MISMATCH: %d of %d differ' % (bad, len(files))) if bad else 'ALL %d IDENTICAL to the web app' % len(files), '| total time js %.1f s, rust %.1f s' % (tj / 1000, tr / 1000))
sys.exit(1 if bad else 0)
