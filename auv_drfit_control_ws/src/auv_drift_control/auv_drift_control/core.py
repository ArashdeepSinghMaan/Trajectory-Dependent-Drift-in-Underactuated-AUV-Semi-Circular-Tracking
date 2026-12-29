"""Pure Python control/geometry: no ROS dependency. All angles in radians."""
import math
from dataclasses import dataclass

PI = math.pi

def clamp(x, lo, hi):
    return min(max(x, lo), hi)

def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))

@dataclass
class State:
    x: float; y: float; z: float; yaw: float; u: float; v: float; r: float
    roll: float = 0.; pitch: float = 0.

class Arc:
    """Start at a fixed point tangent to yaw; positive direction is CCW."""
    def __init__(self, x, y, yaw, radius, direction=1):
        self.radius, self.direction = radius, direction
        self.cx = x - direction*radius*math.sin(yaw)
        self.cy = y + direction*radius*math.cos(yaw)
        self.theta0 = yaw - direction*PI/2
        self.previous = self.theta0
        self.raw = 0.
    def ref(self, progress):
        a = self.theta0 + self.direction*clamp(progress,0.,PI)
        return self.cx+self.radius*math.cos(a), self.cy+self.radius*math.sin(a), wrap(a+self.direction*PI/2), a
    def project(self, x, y):
        rho = math.hypot(x-self.cx,y-self.cy)
        if rho < 1e-6:
            raise ValueError('circle projection singular at centre')
        a = math.atan2(y-self.cy,x-self.cx)
        self.raw += self.direction*wrap(a-self.previous)
        self.previous = a
        p = clamp(self.raw,0.,PI)
        xd,yd,tangent,theta = self.ref(p)
        ex,ey=x-xd,y-yd
        cross=ex*math.cos(theta)+ey*math.sin(theta)
        along=ex*math.cos(tangent)+ey*math.sin(tangent)
        return p, cross, along, xd, yd, tangent, rho

class PIControl:
    def __init__(self, kp, ki, lo, hi):
        self.kp,self.ki,self.lo,self.hi=kp,ki,lo,hi
        self.integral=0.
    def update(self, error, dt, ff=0., scale=1.):
        candidate=self.integral+self.ki*error*dt
        raw=ff+scale*(self.kp*error+candidate)
        if self.lo <= raw <= self.hi or (raw>self.hi and error<0) or (raw<self.lo and error>0):
            self.integral=clamp(candidate,-100.,100.)
        raw=ff+scale*(self.kp*error+self.integral)
        return clamp(raw,self.lo,self.hi), raw
    def reset(self): self.integral=0.

class Controller:
    def __init__(self, p):
        self.p=p
        self.speed=PIControl(p['speed_kp'],p['speed_ki'],0.,p['thrust_max'])
        self.yaw=PIControl(p['yaw_kp'],p['yaw_ki'],-p['fin_max'],p['fin_max'])
        self.beta=0.; self.last_fin=0.
    def surge(self, u, dt):
        p=self.p; target=p['speed']
        return self.speed.update(target-u,dt,p['drag_ff']*target**2)
    def step(self, state, arc, dt):
        p=self.p
        progress,cross,along,xd,yd,tangent,rho=arc.project(state.x,state.y)
        U=math.hypot(state.u,state.v)
        valid=U>=p['course_min_speed']
        beta=math.atan2(state.v,state.u) if valid else math.nan
        chi=wrap(state.yaw+beta) if valid else math.nan
        if state.u>=p['min_steer_speed']:
            self.beta += dt/(p['beta_tau']+dt)*wrap(beta-self.beta)
        else:
            self.beta=0.
        chi_cmd=wrap(tangent+arc.direction*math.atan2(cross,p['lookahead']))
        psi_cmd=wrap(chi_cmd-clamp(self.beta,-p['beta_limit'],p['beta_limit']))
        r_ff=arc.direction*p['speed']/arc.radius
        r_cmd=clamp(r_ff+p['heading_kp']*wrap(psi_cmd-state.yaw),-p['r_max'],p['r_max'])
        thrust,raw_thrust=self.surge(state.u,dt)
        authority=state.u>=p['min_steer_speed']
        raw_fin=0.; requested=0.
        if authority:
            # Empirical rate/fin gain at a calibration speed; U scaling is
            # a heuristic, not exact inversion of the hydrodynamic plant.
            scale=clamp(p['cal_speed']/state.u,0.5,2.0)
            ff=scale*r_ff/p['yaw_gain']
            requested,raw_fin=self.yaw.update(r_cmd-state.r,dt,ff,scale)
            # back-calculate for rate limiting, using the actual limited output
            limited=clamp(requested,self.last_fin-p['fin_rate']*dt,self.last_fin+p['fin_rate']*dt)
            self.yaw.integral += (limited-requested)/scale*min(1.,dt*2.)
        else:
            self.yaw.reset(); limited=0.
        self.last_fin=limited
        return dict(progress=progress, raw_progress=arc.raw, s=arc.radius*progress,
                    x_d=xd,y_d=yd,yaw_d=tangent,along=along,cross=cross,
                    speed_ground=U,beta=beta,chi=chi,heading_error=wrap(state.yaw-tangent),
                    course_error=wrap(chi-tangent) if valid else math.nan,
                    beta_filtered=self.beta,chi_cmd=chi_cmd,psi_cmd=psi_cmd,
                    yawrate_d=r_ff,r_cmd=r_cmd,thrust=thrust,thrust_raw=raw_thrust,
                    fin=p['fin_sign']*limited,fin_raw=p['fin_sign']*raw_fin,
                    fin_sat=int(abs(raw_fin)>=p['fin_max']-1e-9),
                    rate_limited=int(abs(requested-limited)>1e-8),
                    thrust_sat=int(raw_thrust<=0. or raw_thrust>=p['thrust_max']),authority=int(authority),
                    radial_distance=rho)
