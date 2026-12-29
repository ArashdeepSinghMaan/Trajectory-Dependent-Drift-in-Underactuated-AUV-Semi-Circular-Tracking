DEFAULTS=dict(mode='calibration', radius=10., speed=0.5, direction=1,
    start_x=0., start_y=0., start_yaw=0., start_tol=0.5, heading_tol=0.25,
    odom_topic='/my_lrauv_modified/submarine/odometry',
    thrust_topic='/my_lrauv_modified/propeller/thrust',
    fin_topic='/my_lrauv_modified/submarine/yaw/fin/pos',
    joint_topic='/joint_states', joint_name='vertical_fins_joint', twist_frame='body',
    output='~/auv_drift_runs/calibration.csv', calibration_file='',
    thrust_max=2.5,fin_max=0.261799,fin_rate=0.15,fin_sign=1.,yaw_gain=0.1,cal_speed=0.5,
    speed_kp=20.,speed_ki=2.,drag_ff=6.2282,lookahead=3.,heading_kp=0.35,
    yaw_kp=2.5,yaw_ki=0.3,r_max=0.35,beta_tau=0.5,beta_limit=0.8,
    min_steer_speed=0.12,course_min_speed=0.03,cal_fin=0.12,
    cal_warmup=45.,cal_pulse=25.,cal_neutral=15.,cal_min_rate=0.004,
    cal_min_speed=0.25, max_start_speed=0.05,timeout_factor=2.5,
    max_cross=10.,end_tol=1.,odom_timeout=2.,max_dt=0.5,log_hz=20.,
    max_tilt=0.35,max_depth_change=1.0)

def validate(p):
    import math
    for k,v in p.items():
        if isinstance(v,(int,float)) and not math.isfinite(v): raise ValueError(k+' must be finite')
    for k in ('radius','speed','thrust_max','fin_max','fin_rate','yaw_gain','cal_speed','lookahead','heading_kp','r_max','beta_tau','beta_limit','min_steer_speed','course_min_speed','cal_fin','cal_warmup','cal_pulse','cal_neutral','cal_min_rate','cal_min_speed','max_start_speed','timeout_factor','max_cross','end_tol','odom_timeout','max_dt','log_hz','start_tol','heading_tol','max_tilt','max_depth_change'):
        if p[k]<=0: raise ValueError(k+' must be positive')
    for k in ('speed_kp','speed_ki','drag_ff','yaw_kp','yaw_ki'):
        if p[k]<0: raise ValueError(k+' must be nonnegative')
    if p['direction'] not in (-1,1) or p['fin_sign'] not in (-1.,1.): raise ValueError('invalid direction/sign')
    if p['thrust_max']>2.5 or p['fin_max']>0.261799 or p['cal_fin']>p['fin_max']: raise ValueError('actuator envelope exceeded')
    if p['speed']<=p['min_steer_speed'] or p['course_min_speed']>p['min_steer_speed']: raise ValueError('invalid speed thresholds')
    if p['twist_frame'] not in ('body','world') or p['mode'] not in ('arc','calibration'): raise ValueError('invalid mode/frame')
