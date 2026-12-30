#!/usr/bin/env python3
"""Summarize measured steady-turn response. Do not infer global physical limits."""
import sys,json,math
from pathlib import Path
import numpy as np
import pandas as pd
if len(sys.argv)!=3: raise SystemExit('Usage: analyze_fin_map.py INPUT_DIR OUTPUT_CSV')
rows=[]
for f in sorted(Path(sys.argv[1]).glob('*.json')):
    m=json.loads(f.read_text()); p=m['parameters']
    if p['mode']!='calibration': continue
    d=pd.read_csv(f.with_suffix('.csv'))
    assert len(d)==m['rows'] and np.all(np.diff(d.time)>0),f
    # Last 20 seconds in each phase; do not select by yaw response magnitude.
    for phase in ['neutral','plus','minus']:
        a=d[d.phase==phase].copy()
        if a.empty: continue
        a=a[a.time>=a.time.iloc[-1]-20].copy()
        if 'command_applied' in a: a=a[a.command_applied==1]
        if a.empty: continue
        U=np.hypot(a.u,a.v); beta=np.arctan2(a.v,a.u); chi=np.unwrap(a.yaw+beta)
        course_rate=np.polyfit(a.time,chi,1)[0] if len(a)>1 else np.nan
        yaw_rate=a.r.mean(); actual=a.fin_actual.dropna() if 'fin_actual' in a else pd.Series(dtype=float)
        speed=a.u.mean(); command=a.fin.mean(); n=len(a)
        half=n//2
        drift=float(abs(a.r.iloc[half:].mean()-a.r.iloc[:half].mean())) if half else np.nan
        covered=float(a.time.iloc[-1]-a.time.iloc[0]); feedback=len(actual)/n
        # Quality flags are provisional, not proof of equilibrium.
        speed_ok=abs(speed-p['speed'])<=.05*p['speed']
        steady_ok=covered>=19 and drift<=.002
        rows.append(dict(run=f.stem,status=m['status'],phase=phase,target_speed=p['speed'],target_fin_mag=p['cal_fin'],samples=n,tail_seconds=covered,mean_surge=speed,mean_sway=a.v.mean(),mean_yaw_rate=yaw_rate,estimated_course_rate=course_rate,mean_sideslip_deg=np.degrees(beta).mean(),mean_fin_cmd_rad=command,mean_fin_actual_rad=actual.mean() if len(actual) else np.nan,feedback_fraction=feedback,mean_ground_speed=U.mean(),effective_radius_m=U.mean()/abs(course_rate) if abs(course_rate)>1e-5 else np.nan,yaw_tail_half_difference=drift,speed_ok=speed_ok,steady_ok=steady_ok,usable_response=(m['status']=='calibration_complete' and speed_ok and steady_ok),usable_joint_map=(m['status']=='calibration_complete' and speed_ok and steady_ok and feedback>=.95)))
if not rows: raise SystemExit('No calibration logs found')
pd.DataFrame(rows).to_csv(sys.argv[2],index=False)
print('Wrote',sys.argv[2],len(rows),'phase summaries. Inspect flags and traces before fitting.')
