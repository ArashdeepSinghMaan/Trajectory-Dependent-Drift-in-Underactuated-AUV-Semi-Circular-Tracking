"""Offline analysis. Use: ros2 run auv_drift_control analyze RUN_DIR --out ANALYSIS_DIR"""
import argparse,csv,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def load(path):
    with path.open() as f: rows=list(csv.DictReader(f))
    if not rows: raise ValueError('empty log')
    d={}
    for k in rows[0]:
        if k=='phase': continue
        d[k]=np.array([float(r[k]) if r[k] not in ('',None) else np.nan for r in rows])
    return d,rows

def integrate(y,x):
    return float(np.sum((y[:-1]+y[1:])*0.5*np.diff(x)))

def time_mean(y,t):
    good=np.isfinite(y)&np.isfinite(t)
    if len(y)<2: return math.nan
    pair=good[1:]&good[:-1]; dt=np.diff(t)[pair]
    if dt.sum()<=0: return math.nan
    return float(np.sum((y[1:][pair]+y[:-1][pair])*0.5*dt)/dt.sum())

def spatial(d,L):
    # First forward crossing of each path coordinate. Recrossings do not
    # double-count distance. Interpolate on a uniform arc-length grid.
    s=d['s']; raw=d['raw_progress']*L/math.pi; e=d['cross']; valid=np.isfinite(s)&np.isfinite(e)&np.isfinite(raw)
    s=s[valid]; raw=raw[valid]; e=e[valid]
    if len(s)<2: raise ValueError('not enough spatial samples')
    # Interpolate endpoint crossing using raw angle (clipped s would bias it).
    for target in (0.,L):
        for i in range(1,len(s)):
            if raw[i-1]<target<=raw[i]:
                f=(target-raw[i-1])/(raw[i]-raw[i-1]); e[i]=e[i-1]+f*(e[i]-e[i-1]); s[i]=target; break
    # Running maximum picks first passage, no sorting or repeated distance.
    idx=[0]
    for i in range(1,len(s)):
        if s[i]>s[idx[-1]]+1e-9: idx.append(i)
    ss=s[idx]; ee=e[idx]; span=ss[-1]-ss[0]
    if span<=1e-8: raise ValueError('no forward path progress')
    grid=np.linspace(ss[0],ss[-1],max(2,int(np.ceil(span/0.02))+1)); vals=np.interp(grid,ss,ee)
    return grid,vals,ss[0],ss[-1]

def analyze(path,out):
    m=json.loads(path.with_suffix('.json').read_text()); p=m['parameters']; d,rows=load(path); t=d['time']
    if len(t)<2 or not np.all(np.isfinite(t)) or np.any(np.diff(t)<=0): raise ValueError('invalid or nonmonotonic time')
    out.mkdir(parents=True,exist_ok=True); name=path.stem
    if p['mode']=='calibration':
        fig,ax=plt.subplots(3,1,figsize=(9,8),sharex=True)
        for a,keys,label in zip(ax,[['u','speed_d'],['r'],['fin','fin_actual']],['Surge (m/s)','Yaw rate (rad/s)','Fin (rad)']):
            for k in keys: a.plot(t,d[k],label=k)
            a.set_ylabel(label); a.grid(alpha=.3); a.legend()
        ax[-1].set_xlabel('Simulation elapsed time (s)'); fig.tight_layout(); fig.savefig(out/(name+'_calibration.png'),dpi=180); plt.close(fig)
        return None
    L=math.pi*p['radius']; completed=m['status']=='completed'; cmd=d['command_applied']==1
    metric=dict(run=name,status=m['status'],radius=p['radius'],speed=p['speed'],direction=p['direction'],completed=int(completed),duration_s=t[-1]-t[0],nominal_duration_s=L/p['speed'],max_progress_pct=100*np.nanmax(d['s'])/L,mean_surge_mps=time_mean(d['u'],t),mean_ground_speed_mps=time_mean(d['speed_ground'],t),surge_rmse_mps=math.sqrt(time_mean((d['u']-p['speed'])**2,t)),yaw_rate_rmse_rad_s=math.sqrt(time_mean((d['r']-d['yawrate_d'])**2,t)),mean_abs_sway_mps=time_mean(abs(d['v']),t),heading_rmse_deg=math.degrees(math.sqrt(time_mean(d['heading_error']**2,t))),course_rmse_deg=math.degrees(math.sqrt(time_mean(d['course_error']**2,t))),sideslip_mean_abs_deg=math.degrees(time_mean(abs(d['beta']),t)),cross_time_rmse_m=math.sqrt(time_mean(d['cross']**2,t)),max_sample_cross_m=float(np.nanmax(abs(d['cross']))),fin_saturation_pct=100*time_mean(np.where(cmd,d['fin_sat'],np.nan),t),thrust_saturation_pct=100*time_mean(np.where(cmd,d['thrust_sat'],np.nan),t),fin_rate_limited_pct=100*time_mean(np.where(cmd,d['rate_limited'],np.nan),t),low_authority_pct=100*time_mean(np.where(cmd,1-d['authority'],np.nan),t),depth_range_m=float(np.ptp(d['z'])),fin_feedback_coverage_pct=100*float(np.isfinite(d['fin_actual']).mean()))
    metric['cross_iae_m_s']=integrate(abs(d['cross']),t) if np.all(np.isfinite(d['cross'])) else math.nan
    # Distinguish failed/partial arcs from full-path spatial statistics.
    metric.update(spatial_coverage_pct=0.,partial_mean_abs_cross_m=math.nan,partial_abs_integral_m2=math.nan,spatial_mean_abs_cross_m=math.nan,spatial_max_abs_cross_m=math.nan,spatial_terminal_cross_m=math.nan,spatial_abs_integral_m2=math.nan)
    try:
        grid,vals,s0,s1=spatial(d,L); area=integrate(abs(vals),grid); metric.update(spatial_coverage_pct=100*(s1-s0)/L,partial_mean_abs_cross_m=area/(s1-s0),partial_abs_integral_m2=area)
        if completed and s0<=0.02 and L-s1<=0.02:
            metric.update(spatial_mean_abs_cross_m=area/(s1-s0),spatial_max_abs_cross_m=float(np.max(abs(vals))),spatial_terminal_cross_m=float(vals[-1]),spatial_abs_integral_m2=area)
        np.savetxt(out/(name+'_spatial.csv'),np.c_[grid,vals],delimiter=',',header='s_m,cross_m',comments='')
    except ValueError: grid=vals=None
    a0=p['start_yaw']-p['direction']*math.pi/2; a=a0+p['direction']*np.linspace(0,math.pi,400)
    cx=p['start_x']-p['direction']*p['radius']*math.sin(p['start_yaw']); cy=p['start_y']+p['direction']*p['radius']*math.cos(p['start_yaw'])
    fig,ax=plt.subplots(figsize=(7,6)); ax.plot(cx+p['radius']*np.cos(a),cy+p['radius']*np.sin(a),'--',label='Reference'); ax.plot(d['x'],d['y'],label='Actual'); ax.scatter([d['x'][0],d['x'][-1]],[d['y'][0],d['y'][-1]],marker='o',label='Start/end'); ax.axis('equal'); ax.set(xlabel='x (m)',ylabel='y (m)',title=f'{name}: {m["status"]}'); ax.grid(alpha=.3); ax.legend(); fig.tight_layout(); fig.savefig(out/(name+'_path.png'),dpi=180); plt.close(fig)
    fig,ax=plt.subplots(4,1,figsize=(9,10),sharex=True)
    ax[0].plot(d['s'],d['cross'],label='Signed'); ax[0].plot(d['s'],abs(d['cross']),label='Absolute',alpha=.6)
    for k in ['heading_error','course_error','beta']: ax[1].plot(d['s'],np.degrees(d[k]),label=k)
    for k in ['u','v','speed_d']: ax[2].plot(d['s'],d[k],label=k)
    for k in ['r','yawrate_d','r_cmd']: ax[3].plot(d['s'],d[k],label=k)
    for a,label in zip(ax,['Cross-track (m)','Angle (deg)','Speed (m/s)','Yaw rate (rad/s)']): a.set_ylabel(label); a.grid(alpha=.3); a.legend(loc='best')
    ax[-1].set_xlabel('Projected arc length (m)'); fig.tight_layout(); fig.savefig(out/(name+'_progress.png'),dpi=180); plt.close(fig)
    fig,ax=plt.subplots(3,1,figsize=(9,8),sharex=True)
    for a,keys,label in zip(ax,[['thrust','thrust_raw'],['fin','fin_actual'],['z']],['Thrust command (N)','Fin (rad)','z (m)']):
        for k in keys: a.plot(t,d[k],label=k)
        a.set_ylabel(label); a.grid(alpha=.3); a.legend()
    ax[-1].set_xlabel('Simulation elapsed time (s)'); fig.tight_layout(); fig.savefig(out/(name+'_actuators.png'),dpi=180); plt.close(fig)
    return metric

def write_csv(path,rows):
    if rows:
        with path.open('w',newline='') as f: w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('runs',type=Path); ap.add_argument('--out',type=Path,default=Path('analysis')); args=ap.parse_args(); args.out.mkdir(parents=True,exist_ok=True)
    paths=[args.runs] if args.runs.is_file() else sorted(args.runs.rglob('*.csv'))
    results=[]; failures=[]
    for path in paths:
        try:
            if not path.with_suffix('.json').exists(): raise ValueError('missing sidecar JSON')
            r=analyze(path,args.out)
            if r: results.append(r)
        except Exception as e: failures.append(dict(run=str(path),error=str(e))); print(f'ERROR {path}: {e}')
    write_csv(args.out/'run_metrics.csv',results); write_csv(args.out/'analysis_errors.csv',failures)
    groups=[]
    for key in sorted({(r['radius'],r['speed'],r['direction']) for r in results}):
        rs=[r for r in results if (r['radius'],r['speed'],r['direction'])==key]; g=dict(radius=key[0],speed=key[1],direction=key[2],n=len(rs),n_completed=sum(r['completed'] for r in rs))
        for k in ['spatial_mean_abs_cross_m','spatial_max_abs_cross_m','spatial_terminal_cross_m','spatial_abs_integral_m2','mean_surge_mps','fin_saturation_pct','sideslip_mean_abs_deg']:
            vals=[r[k] for r in rs if r['completed'] and math.isfinite(r[k])]; g[k+'_n']=len(vals); g[k+'_mean']=float(np.mean(vals)) if vals else math.nan; g[k+'_sd']=float(np.std(vals,ddof=1)) if len(vals)>1 else math.nan
        groups.append(g)
    write_csv(args.out/'condition_summary.csv',groups)
    for fixed,axis,label in [('speed','radius','Radius (m)'),('radius','speed','Speed (m/s)')]:
        fig,ax=plt.subplots(figsize=(7,5)); plotted=False
        for value,direction in sorted({(g[fixed],g['direction']) for g in groups}):
            gs=sorted([g for g in groups if g[fixed]==value and g['direction']==direction and math.isfinite(g['spatial_mean_abs_cross_m_mean'])],key=lambda g:g[axis])
            if gs:
                ax.errorbar([g[axis] for g in gs],[g['spatial_mean_abs_cross_m_mean'] for g in gs],yerr=[g['spatial_mean_abs_cross_m_sd'] if math.isfinite(g['spatial_mean_abs_cross_m_sd']) else 0 for g in gs],marker='o',label=f'{fixed}={value:g}, dir={direction}'); plotted=True
        if plotted: ax.set(xlabel=label,ylabel='Spatial mean |CTE| (m)',title='Completed runs only; bars = sample SD'); ax.grid(alpha=.3); ax.legend(); fig.tight_layout(); fig.savefig(args.out/(axis+'_sensitivity.png'),dpi=180)
        plt.close(fig)
    print(f'{len(results)} arc logs analyzed, {len(failures)} rejected. Output: {args.out}')
    if failures: raise SystemExit(1)
if __name__=='__main__': main()
