import math
from auv_drift_control.core import Arc,State,Controller,PIControl,wrap
from auv_drift_control.settings import DEFAULTS,validate

def test_geometry():
    for direction in (-1,1):
        a=Arc(0,0,0,10,direction)
        for theta in [0,.3,1,2,3,math.pi]:
            x,y,yaw,_=a.ref(theta); p,e,l,*_=a.project(x,y)
            assert abs(p-theta)<1e-8 and abs(e)<1e-8 and abs(l)<1e-8
        a=Arc(0,0,0,10,direction); x,y,yaw,_=a.ref(.5)
        x=a.cx+1.1*(x-a.cx); y=a.cy+1.1*(y-a.cy)
        p,e,*_=a.project(x,y); assert abs(e-1)<1e-8
        c=Controller(dict(DEFAULTS,direction=direction)); out=c.step(State(x,y,-2,yaw,.5,0,0),a,.05)
        assert direction*wrap(out['chi_cmd']-yaw)>0

def test_limits_and_beta():
    p=dict(DEFAULTS); validate(p); a=Arc(0,0,0,10); c=Controller(p)
    for _ in range(100):
        d=c.step(State(0,0,-2,0,.5,.1,0),a,.05)
        assert 0<=d['thrust']<=2.5 and abs(d['fin'])<=.261799
    assert abs(d['beta']-math.atan2(.1,.5))<1e-8
    assert abs(wrap(d['course_error']-d['heading_error']-d['beta']))<1e-8
    assert d['psi_cmd']<d['chi_cmd']
    assert c.step(State(0,0,-2,0,0,0,0),a,.05)['fin']==0

def test_antiwindup():
    p=PIControl(2,1,0,1)
    for _ in range(100): assert p.update(10,.1)[0]==1
    assert p.integral==0

def test_spatial():
    import numpy as np
    from auv_drift_control.analyze import spatial,integrate
    s=np.array([0,1,2,1.5,3,4]); L=4
    d={'s':s,'raw_progress':s*math.pi/L,'cross':np.ones(len(s))*2}
    grid,e,a,b=spatial(d,L); assert a==0 and b==L and abs(integrate(e,grid)-8)<1e-9

def test_simulated_feedback():
    # Synthetic first-order yaw plant, NOT Gazebo/physical validation.
    p=dict(DEFAULTS,yaw_gain=.4); a=Arc(0,0,0,10); c=Controller(p); s=State(0,0,-2,0,.5,0,0)
    dt=.02
    for _ in range(6000):
        d=c.step(s,a,dt)
        s.r+=dt*(.4*d['fin']-s.r)/1.5; s.yaw=wrap(s.yaw+dt*s.r)
        s.x+=dt*s.u*math.cos(s.yaw); s.y+=dt*s.u*math.sin(s.yaw)
        if a.raw>=math.pi: break
    assert a.raw>=math.pi and abs(d['cross'])<1.
