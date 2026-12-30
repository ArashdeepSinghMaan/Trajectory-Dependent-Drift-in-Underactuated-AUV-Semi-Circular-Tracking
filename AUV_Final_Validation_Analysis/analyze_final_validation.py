#!/usr/bin/env python3
"""Audit the final path-relative perturbation and calibrated steering experiments.
Usage: python3 analyze_final_validation.py RELATIVE_DIR FIN_DIR OUTPUT_DIR
Requires numpy, pandas, matplotlib.
"""
from pathlib import Path
import argparse, json, math, re, hashlib
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

CONDITIONS={'Yplus':(.1,0,'+0.1 m lateral'),'Yminus':(-.1,0,'−0.1 m lateral'),
            'Hplus':(0,1,'+1° heading'),'Hminus':(0,-1,'−1° heading')}
EXPECTED_REL={'PR_R%d_%s'%(r,k) for r in (15,16) for k in CONDITIONS}
EXPECTED_FIN={'map_V05_D'+s for s in ('005','010','015','020','021','022','024','026')}
COLORS={'Yplus':'#0072B2','Yminus':'#D55E00','Hplus':'#009E73','Hminus':'#CC79A7'}
ORIGINAL='9d2b81c2221edc1839a73d6e6e228d6f7a2e4a3bd1efcca62b012a6f700be261'
CORRECTED='49f9764551efae500cc38c92b33b9bccd4fe74233d71fd7f7ae04fef9bc7333f'

def load(p):
    m=json.loads(p.read_text()); d=pd.read_csv(p.with_suffix('.csv'))
    assert len(d)==m['rows'] and len(d)>1 and np.all(np.diff(d.time)>0),p
    return m,d

def hashes(p):
    txt=p.with_suffix('.environment.txt').read_text()
    result={}
    for line in txt.splitlines():
        match=re.match(r'([a-f0-9]{64})\s+(.+)',line)
        if match:
            digest,path=match.groups()
            for target in ('model.sdf','control.sdf','cal_corrected.json','controller.yaml','node.py','core.py'):
                if path.endswith('/'+target):
                    if target in result: assert result[target]==digest,(p,target)
                    result[target]=digest
    return result

def meta_variation(items):
    return [k for k in items[0] if len({json.dumps(a[k],sort_keys=True) for a in items})>1]

def main():
    parser=argparse.ArgumentParser();parser.add_argument('relative',type=Path);parser.add_argument('fin',type=Path);parser.add_argument('out',type=Path)
    a=parser.parse_args(); out=a.out
    (out/'results').mkdir(parents=True,exist_ok=True); (out/'figures').mkdir(parents=True,exist_ok=True)
    assert {p.stem for p in a.relative.glob('*.json')}==EXPECTED_REL,'Unexpected perturbation run set'
    assert {p.stem for p in a.fin.glob('*.json')}==EXPECTED_FIN,'Unexpected fin run set'
    rows=[]; data={}; prov=[]; pars=[]
    for p in sorted(a.relative.glob('*.json')):
        m,d=load(p); par=m['parameters']; pars.append(par); f,e=d.iloc[0],d.iloc[-1]; k=p.stem.split('_')[-1]; y,h,label=CONDITIONS[k]
        radius=par['radius']; sx,sy,sh=[par[k] for k in ('start_x','start_y','start_yaw')]
        assert radius in (15.,16.) and par['speed']==.5 and par['direction']==1 and par['mode']=='arc'
        assert abs(sx)<1e-8 and abs(sy+y)<1e-8 and abs(sh+math.radians(h))<1e-8
        dx=d.x-sx; dy=d.y-sy
        xx=math.cos(sh)*dx+math.sin(sh)*dy; yy=-math.sin(sh)*dx+math.cos(sh)*dy
        h0=math.degrees(math.atan2(math.sin(f.yaw-sh),math.cos(f.yaw-sh)))
        valid=abs(xx.iloc[0])<=.005 and abs(yy.iloc[0]-y)<=.005 and abs(h0-h)<=.1 and math.hypot(f.u,f.v)<=.01 and abs(f.r)<=.005
        assert valid and m['status'] in ('completed','endpoint_miss','path_departure','path_timeout'),p
        ep=math.hypot(xx.iloc[-1],yy.iloc[-1]-2*radius)
        assert (ep<=par['end_tol'])==(m['status']=='completed'),p
        cmd=d[d.command_applied.eq(1)]
        fin_sat=cmd.fin_sat.mean(); authority=cmd[cmd.authority.eq(1)].fin_sat.mean()
        data[(radius,k)]=(xx,yy,d)
        rows.append(dict(run=p.stem,radius_m=radius,condition=label,requested_y_m=y,requested_yaw_deg=h,
            initial_x_rel_m=xx.iloc[0],initial_y_rel_m=yy.iloc[0],initial_yaw_rel_deg=h0,
            initial_surge_mps=f.u,initial_sway_mps=f.v,initial_yaw_rate_rad_s=f.r,initial_check_pass=valid,
            status=m['status'],samples=len(d),duration_s=e.time,progress_pct=m['progress_rad']*100/math.pi,
            rms_cte_m=np.sqrt(np.mean(d.cross**2)),max_abs_cte_m=d.cross.abs().max(),initial_cte_m=f.cross,
            terminal_cte_m=e.cross,endpoint_error_m=ep,fin_sat_applied_sample_fraction=fin_sat,
            fin_sat_steering_authority_sample_fraction=authority,thrust_sat_applied_sample_fraction=cmd.thrust_sat.mean()))
        prov.append(dict(run=p.stem,experiment='perturbation',**hashes(p),csv_sha256=hashlib.sha256(p.with_suffix('.csv').read_bytes()).hexdigest()))
    assert set(meta_variation(pars))=={'radius','start_y','start_yaw','output'},meta_variation(pars)
    per=pd.DataFrame(rows); per.to_csv(out/'results/perturbation_metrics.csv',index=False)
    agg=per.groupby('radius_m').agg(valid_runs=('initial_check_pass','sum'),completed=('status',lambda x:(x=='completed').sum()),
        rms_cte_mean_m=('rms_cte_m','mean'),rms_cte_min_m=('rms_cte_m','min'),rms_cte_max_m=('rms_cte_m','max'),
        maximum_absolute_cte_m=('max_abs_cte_m','max'),endpoint_error_min_m=('endpoint_error_m','min'),
        endpoint_error_max_m=('endpoint_error_m','max'),mean_fin_sat_fraction=('fin_sat_applied_sample_fraction','mean'))
    agg.to_csv(out/'results/perturbation_by_radius.csv')
    phases=[];pars=[]
    for p in sorted(a.fin.glob('*.json')):
        m,d=load(p); par=m['parameters']; pars.append(par); v=hashes(p); model=v['model.sdf']
        assert m['status']=='calibration_complete' and par['speed']==.5 and par['mode']=='calibration'
        cohort='original 5' if model==ORIGINAL else 'refinement 3' if model==CORRECTED else 'unknown'
        assert cohort!='unknown',p
        for phase in ('neutral','plus','minus'):
            b=d[d.phase.eq(phase)]; b=b[b.time>=b.time.iloc[-1]-20]; b=b[b.command_applied.eq(1)]
            u,vv=b.u.to_numpy(),b.v.to_numpy(); U=np.hypot(u,vv); beta=np.arctan2(vv,u)
            rate=np.polyfit(b.time,np.unwrap(b.yaw.to_numpy()+beta),1)[0]; actual=b.fin_actual[np.isfinite(b.fin_actual)]
            n=len(b); covered=b.time.iloc[-1]-b.time.iloc[0]; half=n//2
            drift=abs(b.r.iloc[half:].mean()-b.r.iloc[:half].mean()); speed_ok=abs(b.u.mean()-par['speed'])<=.05*par['speed']
            steady_ok=covered>=19 and drift<=.002
            good=speed_ok and steady_ok and len(actual)/n>=.95
            assert good,(p,phase)
            phases.append(dict(run=p.stem,cohort=cohort,model_sha256=model,phase=phase,target_fin_rad=par['cal_fin'],
                target_speed_mps=par['speed'],samples=n,tail_seconds=covered,mean_surge_mps=b.u.mean(),
                mean_sway_mps=b.v.mean(),mean_yaw_rate_rad_s=b.r.mean(),course_rate_rad_s=rate,
                mean_sideslip_deg=np.degrees(beta).mean(),mean_fin_cmd_rad=b.fin.mean(),mean_fin_actual_rad=actual.mean(),
                feedback_fraction=len(actual)/n,max_feedback_age_s=b.fin_age.max(),mean_ground_speed_mps=U.mean(),
                effective_radius_m=U.mean()/abs(rate) if abs(rate)>1e-5 else np.nan,yaw_tail_half_difference=drift,
                speed_ok=speed_ok,steady_ok=steady_ok,usable_joint_map=good))
        prov.append(dict(run=p.stem,experiment='fin_map',**hashes(p),csv_sha256=hashlib.sha256(p.with_suffix('.csv').read_bytes()).hexdigest()))
    assert set(meta_variation(pars))=={'cal_fin','output'},meta_variation(pars)
    pd.DataFrame(prov).to_csv(out/'results/provenance_hashes.csv',index=False)
    ph=pd.DataFrame(phases);ph.to_csv(out/'results/fin_phase_metrics.csv',index=False)
    reference=a.fin/'response_summary.csv'
    if reference.exists():
        old=pd.read_csv(reference)
        for new,old_col in [('mean_yaw_rate_rad_s','mean_yaw_rate'),('course_rate_rad_s','estimated_course_rate'),
                            ('mean_sideslip_deg','mean_sideslip_deg'),('effective_radius_m','effective_radius_m'),('feedback_fraction','feedback_fraction')]:
            assert np.allclose(ph[new],old[old_col],rtol=1e-9,atol=1e-12,equal_nan=True),(new,old_col)
    active=ph[ph.phase.isin(['plus','minus'])].copy()
    active['fin_deg']=np.degrees(active.target_fin_rad)
    for label,k in [('yaw_rate_abs_rad_s','mean_yaw_rate_rad_s'),('course_rate_abs_rad_s','course_rate_rad_s'),
                    ('sideslip_abs_deg','mean_sideslip_deg'),('actual_fin_abs_rad','mean_fin_actual_rad')]:
        active[label]=active[k].abs()
    cols=['fin_deg','actual_fin_abs_rad','yaw_rate_abs_rad_s','course_rate_abs_rad_s','sideslip_abs_deg',
          'mean_surge_mps','mean_ground_speed_mps','effective_radius_m','feedback_fraction']
    g=active.groupby(['target_fin_rad','cohort'])[cols].mean().reset_index()
    g.to_csv(out/'results/fin_magnitude_summary.csv',index=False)
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42})
    def save(fig,name):
        for ext in ('png','pdf'): fig.savefig(out/'figures'/f'{name}.{ext}',dpi=300,bbox_inches='tight')
        plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(7.5,4.4),layout='constrained',sharey=True)
    for R,ax in zip((15,16),axes):
        t=np.linspace(0,np.pi,300); ax.plot(R*np.sin(t),R*(1-np.cos(t)),ls='--',lw=1.3,color='#555',label='Reference')
        for k,(_,_,label) in CONDITIONS.items():
            xx,yy,d=data[(R,k)]; ax.plot(xx,yy,lw=1.3,color=COLORS[k],label=label)
            ax.plot(xx.iloc[-1],yy.iloc[-1],'o',ms=3.5,color=COLORS[k])
        ax.set(xlabel='Path-frame x (m)',title=f'R = {R} m');ax.set_aspect('equal');ax.grid(alpha=.18)
    axes[0].set_ylabel('Path-frame y (m)')
    handles,labels=axes[0].get_legend_handles_labels(); fig.legend(handles,labels,loc='outside lower center',ncols=3,fontsize=8,frameon=False)
    save(fig,'perturbation_paths')
    fig,axes=plt.subplots(1,2,figsize=(7.5,3.7),layout='constrained')
    for R,ax in zip((15,16),axes):
        for k,(_,_,label) in CONDITIONS.items():
            _,_,d=data[(R,k)]; ax.plot(d.time,d.cross,color=COLORS[k],label=label,lw=1.2)
        ax.axhline(0,color='#777',lw=.8,ls='--');ax.grid(alpha=.18);ax.set(xlabel='Simulation time (s)',title=f'R = {R} m')
        ax.set_ylabel('Signed cross-track error (m)')
    handles,labels=axes[0].get_legend_handles_labels();fig.legend(handles,labels,loc='outside lower center',ncols=4,fontsize=8,frameon=False)
    save(fig,'perturbation_cross_track')
    fig,axes=plt.subplots(1,2,figsize=(7.7,3.9),layout='constrained')
    for ax,k,lab in zip(axes,['yaw_rate_abs_rad_s','effective_radius_m'],['Steady yaw-rate magnitude (rad/s)','Effective turning radius (m)']):
        for cohort,style,col in [('original 5','o-','#0072B2'),('refinement 3','s--','#D55E00')]:
            c=g[g.cohort.eq(cohort)]; ax.plot(c.fin_deg,c[k],style,color=col,lw=1.5,ms=5,label=cohort)
        ax.set(xlabel='Fin magnitude (deg)',ylabel=lab);ax.grid(alpha=.18)
    axes[0].annotate('0.03443 rad/s',xy=(np.degrees(.2),g.loc[g.target_fin_rad.eq(.2),'yaw_rate_abs_rad_s'].iloc[0]),xytext=(4.5,.033),
                     arrowprops={'arrowstyle':'-','color':'#0072B2'},color='#0072B2',fontsize=9)
    axes[1].annotate('14.54 m',xy=(np.degrees(.2),g.loc[g.target_fin_rad.eq(.2),'effective_radius_m'].iloc[0]),xytext=(6.5,25),
                     arrowprops={'arrowstyle':'-','color':'#0072B2'},color='#0072B2',fontsize=9)
    handles,labels=axes[0].get_legend_handles_labels();fig.legend(handles,labels,loc='outside lower center',ncols=2,fontsize=9,frameon=False)
    save(fig,'fin_response_by_provenance')
    print('Eight valid relative perturbation trials,',sum(per.status=='completed'),'completed. Eight fin trials, 16 nonzero phases usable. Model hashes distinguish the five original and three refinement trials.')
if __name__=='__main__':main()
