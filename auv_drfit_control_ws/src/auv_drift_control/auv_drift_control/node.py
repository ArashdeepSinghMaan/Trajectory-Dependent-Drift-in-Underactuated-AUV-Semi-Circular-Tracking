"""ROS 2 node, synchronized command/state CSV, calibration gate, and watchdog."""
import csv, json, math, os, time, statistics
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.clock import Clock, ClockType
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
from .core import Arc, Controller, State, wrap
from .settings import DEFAULTS, validate

FIELDS='time stamp dt wall_time phase x y z roll pitch yaw u v r x_d y_d yaw_d speed_d yawrate_d xdot_d ydot_d x_time_d y_time_d yaw_time_d along_time cross_time progress raw_progress s along cross radial_distance speed_ground beta chi heading_error course_error beta_filtered chi_cmd psi_cmd r_cmd thrust thrust_raw fin fin_raw fin_sat rate_limited thrust_sat authority fin_actual fin_age command_applied'.split()

def stamp(msg): return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

def euler(q):
    n=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
    if not math.isfinite(n) or n<1e-9: raise ValueError('invalid quaternion')
    x,y,z,w=q.x/n,q.y/n,q.z/n,q.w/n
    return (math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1.,min(1.,2*(w*y-z*x)))),math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

class Experiment(Node):
    def __init__(self):
        super().__init__('auv_drift_experiment')
        self.p={k:self.declare_parameter(k,v).value for k,v in DEFAULTS.items()}
        p=self.p
        if p['mode']=='arc':
            if not p['calibration_file']: raise ValueError('arc requires a passed calibration_file')
            cal=json.loads(Path(p['calibration_file']).expanduser().read_text())
            if not cal.get('passed'): raise ValueError('calibration did not pass')
            for k in ('fin_sign','yaw_gain','cal_speed'): p[k]=float(cal[k])
            for k in ('odom_topic','thrust_topic','fin_topic','twist_frame','thrust_max','fin_max'):
                if cal['parameters'][k]!=p[k]: raise ValueError('calibration mismatch: '+k)
        validate(p)
        self.ctrl=Controller(p); self.arc=Arc(p['start_x'],p['start_y'],p['start_yaw'],p['radius'],p['direction'])
        self.path=Path(p['output']).expanduser().resolve(); self.path.parent.mkdir(parents=True,exist_ok=True)
        self.file=self.path.open('x',newline=''); self.csv=csv.DictWriter(self.file,fieldnames=FIELDS); self.csv.writeheader(); self.file.flush()
        self.meta=self.path.with_suffix('.json'); self.done=False; self.t0=None; self.last=None; self.last_log=-math.inf; self.last_wall=time.monotonic(); self.last_flush=self.last_wall
        self.fin_actual=math.nan; self.fin_stamp=math.nan; self.phase_rows={'neutral':[],'plus':[],'minus':[]}; self.initial_z=None; self.last_state=None; self.last_progress=0.; self.rows=0
        self.thrust=self.create_publisher(Float64,p['thrust_topic'],10); self.fin=self.create_publisher(Float64,p['fin_topic'],10)
        self.sub=self.create_subscription(Odometry,p['odom_topic'],self.odom,qos_profile_sensor_data)
        self.joint=self.create_subscription(JointState,p['joint_topic'],self.joints,qos_profile_sensor_data)
        self.watch=self.create_timer(0.2,self.watchdog,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.write_meta('running'); self.get_logger().info(f'{p["mode"]}: {self.path}; waiting for odometry')
    def write_meta(self,status,**extra):
        data=dict(status=status,parameters=self.p,rows=self.rows,progress_rad=self.last_progress,**extra)
        tmp=self.meta.with_suffix('.json.tmp'); tmp.write_text(json.dumps(data,indent=2)); os.replace(tmp,self.meta)
    def publish(self,t,f):
        self.thrust.publish(Float64(data=float(t))); self.fin.publish(Float64(data=float(f)))
    def joints(self,msg):
        for i,name in enumerate(msg.name):
            if name==self.p['joint_name'] or name.endswith('::'+self.p['joint_name']):
                if i<len(msg.position): self.fin_actual=msg.position[i]; self.fin_stamp=stamp(msg)
                break
    def finish(self,status,**extra):
        if self.done: return
        self.publish(0.,0.); self.done=True; self.file.flush(); self.file.close(); self.write_meta(status,**extra)
        self.get_logger().info(f'Finished: {status}. Metadata: {self.meta}. Stop node with Ctrl+C.')
    def watchdog(self):
        if self.done: self.publish(0.,0.); return
        if time.monotonic()-self.last_wall>self.p['odom_timeout']:
            if self.t0 is not None: self.finish('odometry_timeout')
            else: self.publish(0.,0.)
    def calibration(self,s,t,dt):
        p=self.p; w=p['cal_warmup']; d=p['cal_pulse']; n=p['cal_neutral']
        if t<w: phase,fin='neutral',0.
        elif t<w+d: phase,fin='plus',p['cal_fin']
        elif t<w+d+n: phase,fin='recovery',0.
        elif t<w+2*d+n: phase,fin='minus',-p['cal_fin']
        else: phase,fin='end',0.
        start={'neutral':0.,'plus':w,'minus':w+d+n}.get(phase,0.)
        duration=w if phase=='neutral' else d
        if phase in self.phase_rows and t-start>=duration*0.6:
            self.phase_rows[phase].append((s.u,s.r))
        thrust,raw=self.ctrl.surge(s.u,dt)
        return phase,dict(thrust=thrust,thrust_raw=raw,fin=fin,fin_raw=fin,thrust_sat=int(raw<=0 or raw>=p['thrust_max']),fin_sat=0,authority=int(s.u>=p['min_steer_speed']))
    def cal_result(self):
        p=self.p; tails={k:dict(count=len(v),u=statistics.median([a for a,b in v]),r=statistics.median([b for a,b in v])) if v else dict(count=0,u=0.,r=0.) for k,v in self.phase_rows.items()}
        a,b,c=(tails[k] for k in ('plus','minus','neutral')); rp=a['r']-c['r']; rm=b['r']-c['r']
        passed=all(z['count']>=10 and z['u']>=p['cal_min_speed'] for z in tails.values()) and rp*rm<0 and min(abs(rp),abs(rm))>=p['cal_min_rate']
        return dict(passed=passed,fin_sign=1. if rp>0 else -1.,yaw_gain=abs(rp-rm)/(2*p['cal_fin']),cal_speed=(a['u']+b['u'])/2,tail_statistics=tails)
    def odom(self,msg):
        if self.done: return
        p=self.p
        try:
            ts=stamp(msg); pos=msg.pose.pose.position; twist=msg.twist.twist
            roll,pitch,yaw=euler(msg.pose.pose.orientation); u,v=twist.linear.x,twist.linear.y; r=twist.angular.z
            if p['twist_frame']=='world':
                # Full world->body rotation; angular z likewise converted.
                c,s=math.cos(yaw),math.sin(yaw); cp,sp=math.cos(pitch),math.sin(pitch); cr,sr=math.cos(roll),math.sin(roll)
                def rotate(a):
                    x=c*a.x+s*a.y; y=-s*a.x+c*a.y; z=a.z
                    xx=cp*x-sp*z; zz=sp*x+cp*z
                    return xx,cr*y+sr*zz,-sr*y+cr*zz
                u,v,_=rotate(twist.linear); _,_,r=rotate(twist.angular)
            s=State(pos.x,pos.y,pos.z,yaw,u,v,r,roll,pitch)
            if not all(math.isfinite(a) for a in vars(s).values()) or not math.isfinite(ts): raise ValueError('nonfinite state')
        except ValueError as e: self.finish('invalid_odometry',reason=str(e)); return
        if self.last is not None and ts<self.last-1e-8: self.finish('clock_reset'); return
        if self.last is not None and ts<=self.last+1e-8: return
        self.last_wall=time.monotonic()
        if self.t0 is None:
            if math.hypot(u,v)>p['max_start_speed'] or abs(r)>0.02: self.finish('invalid_initial_velocity'); return
            if math.hypot(s.x-p['start_x'],s.y-p['start_y'])>p['start_tol'] or abs(wrap(yaw-p['start_yaw']))>p['heading_tol']:
                self.finish('invalid_initial_pose'); return
            self.t0=ts; self.last=ts; self.initial_z=s.z; self.last_state=s
            self.publish(0.,0.)
            if p['mode']=='arc':
                a,cross,along,xd,yd,tangent,rho=self.arc.project(s.x,s.y)
                self.csv.writerow(dict(time=0.,stamp=ts,dt=0.,wall_time=time.time(),phase='arc',**vars(s),speed_d=p['speed'],yawrate_d=p['direction']*p['speed']/p['radius'],progress=a,raw_progress=self.arc.raw,s=a*p['radius'],cross=cross,along=along,x_d=xd,y_d=yd,yaw_d=tangent,heading_error=wrap(yaw-tangent),speed_ground=math.hypot(u,v),radial_distance=rho,thrust=0.,fin=0.,command_applied=1))
                self.rows+=1; self.last_log=0.
            return
        dt=ts-self.last; self.last=ts; t=ts-self.t0
        if dt>p['max_dt']: self.finish('odometry_gap'); return
        if max(abs(roll),abs(pitch))>p['max_tilt'] or abs(s.z-self.initial_z)>p['max_depth_change']:
            self.finish('out_of_plane'); return
        if p['mode']=='calibration': phase,data=self.calibration(s,t,dt)
        else:
            phase='arc'
            try: data=self.ctrl.step(s,self.arc,dt)
            except ValueError as e: self.finish('projection_failure',reason=str(e)); return
            self.last_progress=data['progress']
            tx,ty,th,_=self.arc.ref(t*p['speed']/p['radius'])
            data.update(x_time_d=tx,y_time_d=ty,yaw_time_d=th,along_time=(s.x-tx)*math.cos(th)+(s.y-ty)*math.sin(th),cross_time=p['direction']*((s.x-tx)*math.sin(th)-(s.y-ty)*math.cos(th)),xdot_d=p['speed']*math.cos(data['yaw_d']),ydot_d=p['speed']*math.sin(data['yaw_d']))
        row=dict(time=t,stamp=ts,dt=dt,wall_time=time.time(),phase=phase,**vars(s),speed_d=p['speed'],**data)
        age=ts-self.fin_stamp; row.update(fin_actual=self.fin_actual if 0<=age<=0.5 else math.nan,fin_age=age)
        status=None
        if p['mode']=='calibration' and phase=='end': status='calibration_complete'
        if p['mode']=='arc':
            endx,endy,_,_=self.arc.ref(math.pi)
            if self.arc.raw>=math.pi: status='completed' if math.hypot(s.x-endx,s.y-endy)<=p['end_tol'] else 'endpoint_miss'
            elif abs(data['cross'])>p['max_cross'] or self.arc.raw< -0.5: status='path_departure'
            elif t>p['timeout_factor']*math.pi*p['radius']/p['speed']: status='path_timeout'
        row['command_applied']=int(status is None)
        if status or t-self.last_log>=1/p['log_hz']-1e-8 or self.rows==0:
            self.csv.writerow(row); self.rows+=1; self.last_log=t
        if time.monotonic()-self.last_flush>=1.: self.file.flush(); self.last_flush=time.monotonic()
        if status:
            if status=='calibration_complete': self.finish(status,**self.cal_result())
            else: self.finish(status)
        else: self.publish(data['thrust'],data['fin'])

def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=Experiment(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node is not None:
            if not node.done:
                try: node.finish('interrupted')
                except Exception:
                    if not node.file.closed: node.file.close()
                    node.write_meta('interrupted')
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
