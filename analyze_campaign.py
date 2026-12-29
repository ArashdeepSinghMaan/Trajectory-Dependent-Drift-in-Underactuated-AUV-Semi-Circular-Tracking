"""Reproduce formal campaign analysis from extracted res.zip, 2.zip and the five final run triplets.
Usage: python analyze_campaign.py INPUT_DIR OUTPUT_DIR
"""
import sys, math, json, hashlib
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from package_analysis_reference import spatial, time_mean, integrate
src=Path(sys.argv[1]); out=Path(sys.argv[2]); out.mkdir(exist_ok=True,parents=True)
rows=[]; data={}; grids={}; checks=[]; params=[]
for f in sorted(src.glob('*.json')):
    m=json.loads(f.read_text()); p=m['parameters']; name=f.stem
    if p['mode']!='arc': continue
    df=pd.read_csv(f.with_suffix('.csv')); d={k:df[k].to_numpy(float) for k in df.columns if k!='phase'}; t=d['time']; R=p['radius']; V=p['speed']; L=math.pi*R; status=m['status']; formal=R not in (16,17); cmd=d['command_applied']==1
    assert len(t)==m['rows'] and np.all(np.diff(t)>0) and np.all(np.isfinite(t)),name
    grid,vals,s0,s1=spatial(d,L); area=integrate(abs(vals),grid); full=s0<=.02 and L-s1<=.02
    mean=lambda x:time_mean(x,t)
    tail=t>=t[-1]-30
    endx=p['start_x']-2*p['direction']*R*math.sin(p['start_yaw']); endy=p['start_y']+2*p['direction']*R*math.cos(p['start_yaw'])
    wrap=lambda x:np.arctan2(np.sin(x),np.cos(x))
    angles=wrap(d['heading_error']+d['beta']-d['course_error']); applied=cmd&np.isfinite(d['fin_sat']);
    rec=dict(run=name,stage='formal' if formal else 'follow_up',radius_m=R,speed_mps=V,status=status,completed=int(status=='completed'),evaluable=int(status in ('completed','endpoint_miss','path_departure','path_timeout')),samples=len(t),duration_s=t[-1]-t[0],nominal_duration_s=L/V,progress_pct=100*float(m['progress_rad'])/math.pi,logged_spatial_coverage_pct=100*(s1-s0)/L,covered_mean_abs_cross_m=area/(s1-s0),covered_abs_integral_m2=area,full_success_mean_abs_cross_m=area/(s1-s0) if status=='completed' and full else np.nan,full_success_area_m2=area if status=='completed' and full else np.nan,terminal_cross_m=vals[-1] if full else np.nan,max_cross_m=np.max(abs(d['cross'])),time_rmse_cross_m=math.sqrt(mean(d['cross']**2)),time_iae_cross_m_s=integrate(abs(d['cross']),t),endpoint_distance_last_m=math.hypot(d['x'][-1]-endx,d['y'][-1]-endy),fin_demand_sat_pct=100*mean(np.where(cmd,d['fin_sat'],np.nan)),thrust_demand_sat_pct=100*mean(np.where(cmd,d['thrust_sat'],np.nan)),heading_rmse_deg=np.degrees(math.sqrt(mean(d['heading_error']**2))),course_rmse_deg=np.degrees(math.sqrt(mean(d['course_error']**2))),mean_abs_beta_deg=np.degrees(mean(abs(d['beta']))),surge_rmse_mps=math.sqrt(mean((d['u']-V)**2)),yaw_rmse_rad_s=math.sqrt(mean((d['r']-V/R)**2)),max_yaw_rate_rad_s=np.max(abs(d['r'])),max_fin_cmd_deg=np.degrees(np.max(abs(d['fin'][cmd]))),tail_u_mps=np.mean(d['u'][tail]),tail_v_mps=np.mean(d['v'][tail]),tail_r_rad_s=np.mean(d['r'][tail]),tail_beta_deg=np.degrees(np.nanmean(d['beta'][tail])),tail_heading_deg=np.degrees(np.mean(d['heading_error'][tail])),tail_course_deg=np.degrees(np.nanmean(d['course_error'][tail])),tail_fin_cmd_deg=np.degrees(np.nanmean(d['fin'][tail&cmd])),tail_cross_m=np.mean(d['cross'][tail]),median_log_hz=1/np.median(np.diff(t)),effective_log_hz=(len(t)-1)/(t[-1]-t[0]),fin_feedback_pct=100*np.isfinite(d['fin_actual']).mean(),depth_range_m=np.ptp(d['z']),max_abs_tilt_deg=np.degrees(max(np.max(abs(d['roll'])),np.max(abs(d['pitch'])))))
    rows.append(rec); data[name]=df; grids[name]=(grid,vals)
    params.append({k:v for k,v in p.items() if k not in ('radius','speed','output')})
    env=f.with_name(name+'.environment.txt'); envtext=env.read_text() if env.exists() else ''
    checks.append(dict(run=name,rows_match=len(t)==m['rows'],monotonic_time=bool(np.all(np.diff(t)>0)),monotonic_stamp=bool(np.all(np.diff(d['stamp'])>0)),initial_planar_speed=math.hypot(d['u'][0],d['v'][0]),initial_r=d['r'][0],initial_position_error=math.hypot(d['x'][0]-p['start_x'],d['y'][0]-p['start_y']),angle_identity_max_rad=np.nanmax(abs(angles)),progress_meta_minus_last_rad=m['progress_rad']-d['progress'][-1],environment_present=env.exists(),ros_jazzy='ROS_DISTRO=jazzy' in envtext,gz_8_15='8.15.0' in envtext,csv_sha256=hashlib.sha256(f.with_suffix('.csv').read_bytes()).hexdigest()))
assert all(x==params[0] for x in params), 'logged settings differ'
M=pd.DataFrame(rows); M.to_csv(out/'run_metrics.csv',index=False); pd.DataFrame(checks).to_csv(out/'data_audit.csv',index=False); (out/'frozen_logged_parameters.json').write_text(json.dumps(params[0],indent=2))
F=M[M.stage=='formal']; E=F[F.evaluable==1]; C=F[F.completed==1]; H=M[M.stage=='follow_up']; groups=[]
metrics=['covered_mean_abs_cross_m','covered_abs_integral_m2','full_success_mean_abs_cross_m','full_success_area_m2','terminal_cross_m','max_cross_m','time_rmse_cross_m','time_iae_cross_m_s','endpoint_distance_last_m','fin_demand_sat_pct','thrust_demand_sat_pct','heading_rmse_deg','course_rmse_deg','mean_abs_beta_deg','duration_s','tail_u_mps','tail_v_mps','tail_r_rad_s','tail_beta_deg','tail_heading_deg','tail_course_deg','tail_fin_cmd_deg','surge_rmse_mps','yaw_rmse_rad_s']
for (stage,R,V),g in M.groupby(['stage','radius_m','speed_mps']):
    e=g[g.evaluable==1]; q=dict(stage=stage,radius_m=R,speed_mps=V,n_attempted=len(g),n_evaluable=len(e),n_completed=int(g.completed.sum()),n_interrupted=int((g.status=='interrupted').sum()),success_pct_evaluable=100*e.completed.mean(),status=';'.join(sorted(e.status.unique())))
    for k in metrics:
        a=e[k].dropna(); q[k+'_mean']=a.mean(); q[k+'_sd']=a.std(ddof=1); q[k+'_n']=len(a)
    groups.append(q)
G=pd.DataFrame(groups); G.to_csv(out/'all_condition_summary.csv',index=False); G[G.stage=='formal'].to_csv(out/'formal_condition_summary.csv',index=False); G[G.stage=='follow_up'].to_csv(out/'critical_radius_summary.csv',index=False); H.to_csv(out/'critical_radius_runs.csv',index=False); F[F.evaluable==0].to_csv(out/'interrupted_runs.csv',index=False); assert len(E)==24 and len(H)==6 and (G.n_evaluable==3).all() and E.completed.sum()==18 and H.completed.sum()==6
M.assign(included_in_condition_statistics=M.evaluable.astype(bool)).loc[:, ['run','stage','radius_m','speed_mps','status','included_in_condition_statistics']].to_csv(out/'attempt_manifest.csv',index=False)
print('SAMPLES',len(F),F.samples.sum(),E.samples.sum(),M.samples.sum()); print(G[['radius_m','speed_mps','n_completed','n_evaluable','covered_mean_abs_cross_m_mean','covered_mean_abs_cross_m_sd','max_cross_m_mean','time_rmse_cross_m_mean','endpoint_distance_last_m_mean','fin_demand_sat_pct_mean','thrust_demand_sat_pct_mean','course_rmse_deg_mean','tail_r_rad_s_mean','tail_beta_deg_mean','tail_fin_cmd_deg_mean']].to_string(index=False)); print(H.to_string(index=False)); print(pd.DataFrame(checks).drop(columns=['run','csv_sha256']).describe(include='all').to_string())
# Figures: representative run01 (or follow-up pilot01) and grouped mean/SD.
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'figure.dpi':130,'savefig.dpi':300,'pdf.fonttype':42})
def save(fig,name):
    fig.tight_layout(); fig.savefig(out/(name+'.png'),bbox_inches='tight'); fig.savefig(out/(name+'.pdf'),bbox_inches='tight'); plt.close(fig)
def finish(ax,x,y): ax.set(xlabel=x,ylabel=y); ax.grid(alpha=.22); ax.legend(fontsize=8)
rad=pd.concat([E[E.speed_mps==.5],H]); sp=E[E.radius_m==25];
fig,ax=plt.subplots(figsize=(7.3,5.4))
for R in [10,15,16,17,20,25,30]:
    name=f'R{R}_V05_'+('pilot01' if R in (16,17) else 'run01'); d=data[name]; a=np.linspace(0,np.pi,500); line=ax.plot(d.x,d.y,label=f'{R} m ({M.set_index("run").loc[name,"status"].replace("_"," ")})')[0]; ax.plot(R*np.sin(a),R*(1-np.cos(a)),'--',color=line.get_color(),alpha=.65); ax.scatter(d.x.iloc[-1],d.y.iloc[-1],color=line.get_color(),s=15)
ax.set_aspect('equal'); finish(ax,'x (m)','y (m)'); ax.set_title('Curvature sweep: solid actual, dashed reference'); ax.legend(loc='upper left',bbox_to_anchor=(1.02,1),fontsize=8); save(fig,'01_radius_paths')
for name,subset,unit,success in [('02_radius_cross_all',rad,1,False),('03_radius_cross_completed',rad,100,True),('04_speed_cross',sp,100,True)]:
    fig,ax=plt.subplots(figsize=(7,4))
    for (R,V),g in subset.groupby(['radius_m','speed_mps']):
        if success and not g.completed.all():continue
        # show each eligible run, label once per group
        first=True; color=None
        for run in g.run:
            x,y=grids[run]; l=ax.plot(100*x/(np.pi*R),unit*y,label=(f'R={R:g} m' if 'radius' in name else f'V={V:g} m/s') if first else None,color=color,alpha=.85 if first else .35)[0]; color=l.get_color(); first=False
    finish(ax,'Reference arc progress (%)',f'Signed cross-track error ({"cm" if unit==100 else "m"})'); ax.axhline(0,color='gray',lw=.6); save(fig,name)
fig,ax=plt.subplots(figsize=(6.4,4.3))
for st,marker in [('completed','o'),('endpoint_miss','s'),('path_departure','x')]:
    gg=G[(G.stage=='formal')&(G.speed_mps==.5)&(G.status==st)]; ax.errorbar(gg.radius_m,gg.covered_mean_abs_cross_m_mean,yerr=gg.covered_mean_abs_cross_m_sd,fmt=marker,capsize=3,label=('path departure (partial arc)' if st=='path_departure' else st.replace('_',' ')))
P=G[G.stage=='follow_up']; ax.errorbar(P.radius_m,P.covered_mean_abs_cross_m_mean,yerr=P.covered_mean_abs_cross_m_sd,fmt='D',mfc='none',capsize=3,label='follow-up (n=3)'); ax.set_yscale('log'); finish(ax,'Radius (m)','Covered-arc mean |cross-track error| (m)'); save(fig,'05_curvature_transition')
fig,ax=plt.subplots(figsize=(6.4,4.3)); gg=G[G.radius_m==25].sort_values('speed_mps')
for k,label in [('full_success_mean_abs_cross_m','Spatial mean'),('max_cross_m','Sample maximum'),('time_rmse_cross_m','Temporal RMSE')]: ax.errorbar(gg.speed_mps,100*gg[k+'_mean'],yerr=100*gg[k+'_sd'],marker='o',capsize=3,label=label)
finish(ax,'Desired surge speed (m/s)','Deviation (cm)'); ax.set_title('Completed runs; mean ± sample SD (n=3 per speed)'); save(fig,'06_speed_sensitivity')
fig,ax=plt.subplots(figsize=(6.4,4.3))
for k,label in [('tail_beta_deg','Sideslip'),('tail_heading_deg','Heading error'),('tail_course_deg','Course error')]: ax.errorbar(gg.speed_mps,gg[k+'_mean'],yerr=gg[k+'_sd'],marker='o',capsize=3,label=label)
finish(ax,'Desired surge speed (m/s)','Final 30 s angle (deg)'); save(fig,'07_steady_angles')
fig,ax=plt.subplots(figsize=(7,4))
for R in [10,15,16,17,20,25,30]:
    d=data[f'R{R}_V05_'+('pilot01' if R in (16,17) else 'run01')]; ax.plot(d.time,np.degrees(d.fin),label=f'R={R} m')
ax.axhline(15,ls='--',color='gray',lw=1,label='Command limit'); finish(ax,'Simulation time (s)','Fin command (deg)'); save(fig,'08_fin_commands')
fig,ax=plt.subplots(figsize=(7,4))
for v in [3,4,5,6]:
    d=data[f'R25_V0{v}_run01']; ax.plot(d.time,d.u,label=f'{v/10:g} m/s')
finish(ax,'Simulation time (s)','Surge speed (m/s)'); save(fig,'09_surge_response')
