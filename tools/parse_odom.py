import re, sys

path = sys.argv[1] if len(sys.argv) > 1 else '/tmp/odom_matrix.log'
sec = None
mode = None
rows = []
cur = {}
for line in open(path):
    s = line.strip()
    m = re.match(r'sec: (\d+)', s)
    if m:
        sec = int(m.group(1))
    if s == 'linear:':
        mode = 'lin'
        cur = {'sec': sec}
    elif s == 'angular:':
        mode = 'ang'
    elif mode == 'lin' and s.startswith('x:'):
        cur['vx'] = float(s[2:])
    elif mode == 'lin' and s.startswith('y:'):
        cur['vy'] = float(s[2:])
    elif mode == 'ang' and s.startswith('z:'):
        cur['wz'] = float(s[2:])
        rows.append(cur)
        mode = None

if not rows:
    print('no rows')
    sys.exit(0)
t0 = rows[0]['sec']
last = -10
for r in rows:
    t = r['sec'] - t0
    if t - last >= 1:
        print(f"t={t:5.1f} vx={r.get('vx', 0):+.3f} vy={r.get('vy', 0):+.3f} wz={r.get('wz', 0):+.3f}")
        last = t
