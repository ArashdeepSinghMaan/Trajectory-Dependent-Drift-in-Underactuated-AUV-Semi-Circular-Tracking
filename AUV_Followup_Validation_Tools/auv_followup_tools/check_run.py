#!/usr/bin/env python3
import csv,json,math,sys
from pathlib import Path
if len(sys.argv) not in (2,4): raise SystemExit('Usage: check_run.py CSV [EXPECTED_Y EXPECTED_YAW_DEG]')
p=Path(sys.argv[1]).expanduser(); m=json.loads(p.with_suffix('.json').read_text()); d=list(csv.DictReader(p.open())); assert d and len(d)==m['rows'],'Empty log or sample count mismatch'; assert all(float(b['time'])>float(a['time']) for a,b in zip(d,d[1:])),'Nonmonotonic time'
print('Status:',m['status'],'rows:',len(d),'progress %:',100*m['progress_rad']/math.pi)
if len(sys.argv)==4:
    y,deg=map(float,sys.argv[2:]); a=d[0]; x,yy,yaw,u,v,r=[float(a[k]) for k in ('x','y','yaw','u','v','r')]; yaw=math.degrees(yaw)
    print(f'Initial measured x={x:.6f}, y={yy:.6f}, yaw={yaw:.6f} deg; u={u:.6f}, v={v:.6f}, r={r:.6f}; signed CTE={a["cross"]}')
    ok=abs(x)<=.005 and abs(yy-y)<=.005 and abs(yaw-deg)<=.1 and math.hypot(u,v)<=.01 and abs(r)<=.005
    print('Initial perturbation check:', 'PASS' if ok else 'FAIL — do not count as intended condition')
    print('Terminal CTE:',d[-1]['cross']); sys.exit(0 if ok else 1)
else:
    for phase in ('neutral','plus','minus'):
        rows=[a for a in d if a['phase']==phase]; tail=[a for a in rows if float(a['time'])>=float(rows[-1]['time'])-20] if rows else []
        fin=[float(a['fin_actual'] or 'nan') for a in tail]; n=sum(math.isfinite(v) for v in fin); print(phase,'finite fin feedback in last 20s:',f'{n}/{len(fin)}')
        if n: print('  mean actual angle (deg):',math.degrees(sum(v for v in fin if math.isfinite(v))/n))
