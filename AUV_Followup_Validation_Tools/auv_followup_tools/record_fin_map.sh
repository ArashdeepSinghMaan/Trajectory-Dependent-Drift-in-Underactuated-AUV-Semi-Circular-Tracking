#!/usr/bin/env bash
# Optional follow-up only. Run ONE test per freshly restarted simulation.
set -euo pipefail
if [[ $# != 3 ]]; then echo 'Usage: record_fin_map.sh ID SPEED_MPS FIN_MAG_RAD'; exit 2; fi
id=$1; speed=$2; fin=$3
[[ "$id" =~ ^[A-Za-z0-9_-]+$ ]] || exit 2
python3 - "$speed" "$fin" <<'PY'
import sys, math
v,d=map(float,sys.argv[1:]); assert math.isfinite(v) and .3<=v<=.6 and math.isfinite(d) and 0<d<=.261799, 'Use 0.3–0.6 m/s and 0<fin<=0.261799 rad'
PY
: "${MODEL_SDF:?Set actual MODEL_SDF}" "${WORLD_SDF:?Set actual WORLD_SDF}"
root=${AUV_MAP_DIR:-$HOME/auv_fin_map}; mkdir -p "$root"
for ext in csv json environment.txt; do [[ ! -e "$root/$id.$ext" ]] || { echo "ID exists: $id"; exit 2; }; done
cfg="$(ros2 pkg prefix auv_drift_control)/share/auv_drift_control/config/controller.yaml"
{
 date -Iseconds; echo "ROS_DISTRO=${ROS_DISTRO:-unknown}"; gz sim --versions || true
 ros2 topic list -t; ros2 topic info -v /joint_states || true
 timeout 5s ros2 topic echo /joint_states --once || true
 for f in "${MODEL_SDF:-}" "${WORLD_SDF:-}" "$cfg"; do if [[ -f "$f" ]]; then sha256sum "$f"; else printf 'Unrecorded path: %s\n' "$f"; fi; done
 # Hash source files if invoked from the workspace root.
 if [[ -d src/auv_drift_control ]]; then find src/auv_drift_control -type f \( -name '*.py' -o -name '*.yaml' -o -name '*.sh' \) -print0 | sort -z | xargs -0 -r sha256sum; fi
} > "$root/$id.environment.txt" 2>&1
# The existing calibration implementation applies fixed positive and negative
# commands with surge PI. The calibration gain is NOT used for future arc runs.
exec ros2 run auv_drift_control experiment --ros-args --params-file "$cfg" \
 -p mode:=calibration -p output:="$root/$id.csv" -p speed:="$speed" -p cal_fin:="$fin" \
 -p cal_warmup:=90.0 -p cal_pulse:=50.0 -p cal_neutral:=70.0
