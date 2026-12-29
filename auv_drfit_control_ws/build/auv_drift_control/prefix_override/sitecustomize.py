import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/arash-maan/auv_drfit_control_ws/install/auv_drift_control'
