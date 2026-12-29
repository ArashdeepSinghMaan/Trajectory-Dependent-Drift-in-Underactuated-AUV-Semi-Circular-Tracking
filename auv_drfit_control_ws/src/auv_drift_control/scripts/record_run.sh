#!/usr/bin/env bash
# Start the existing Gazebo world separately, and reset it before each run.
set -euo pipefail
if [[ $# -lt 2 ]]; then echo 'Usage: record_run.sh calibration RUN_ID | record_run.sh arc RUN_ID RADIUS SPEED CALIBRATION_JSON [DIRECTION]'; exit 2; fi
mode=$1; id=$2; root=${AUV_RUN_DIR:-$HOME/auv_drift_runs}; mkdir -p "$root"
[[ "$id" =~ ^[A-Za-z0-9_-]+$ ]] || { echo 'Invalid run ID'; exit 2; }
if [[ -e "$root/$id.csv" || -e "$root/$id.json" ]]; then echo 'Run ID already exists'; exit 2; fi
{
 date -Iseconds
 echo "ROS_DISTRO=${ROS_DISTRO:-unknown}"
 ros2 topic list -t
 for t in /my_lrauv_modified/submarine/odometry /my_lrauv_modified/propeller/thrust /my_lrauv_modified/submarine/yaw/fin/pos; do ros2 topic info -v "$t" || true; done
 if command -v gz >/dev/null; then gz sim --versions || true; fi
} > "$root/$id.environment.txt" 2>&1
if [[ "$mode" == calibration ]]; then
 exec ros2 launch auv_drift_control experiment.launch.py mode:=calibration output:="$root/$id.csv"
elif [[ "$mode" == arc && $# -ge 5 ]]; then
 exec ros2 launch auv_drift_control experiment.launch.py mode:=arc output:="$root/$id.csv" radius:="$3" speed:="$4" calibration_file:="$5" direction:="${6:-1}"
else echo 'Invalid arguments'; exit 2; fi
