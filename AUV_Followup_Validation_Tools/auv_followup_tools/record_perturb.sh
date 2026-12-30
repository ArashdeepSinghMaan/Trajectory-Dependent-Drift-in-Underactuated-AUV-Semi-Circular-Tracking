#!/usr/bin/env bash
set -euo pipefail
[[ $# == 4 ]] || { echo 'Usage: record_perturb.sh ID RADIUS Y_OFFSET YAW_DEG'; exit 2; }
id=$1; radius=$2; dy=$3; yaw=$4
[[ "$id" =~ ^[A-Za-z0-9_-]+$ ]] || exit 2
: "${WORLD_SDF:?Set actual WORLD_SDF}" "${MODEL_SDF:?Set actual MODEL_SDF}"
root=${AUV_PERTURB_DIR:-$HOME/auv_perturb_runs}; mkdir -p "$root"
cal=${CAL:-$HOME/auv_drift_runs/cal_corrected.json}
for ext in csv json environment.txt provenance.txt; do [[ ! -e "$root/$id.$ext" ]] || { echo "ID exists: $id"; exit 2; }; done
python3 - "$WORLD_SDF" "$dy" "$yaw" "$radius" <<'PY'
import sys,math,xml.etree.ElementTree as E
p,y,deg,r=sys.argv[1:]; y,deg,r=map(float,(y,deg,r)); assert r in (15.,16.) and y in (-.1,0.,.1) and deg in (-1.,0.,1.) and ((y==0)!=(deg==0)),'Invalid test condition'
i=[a for w in E.parse(p).getroot().findall('world') for a in w.findall('include') if a.findtext('name')=='my_lrauv_modified']; assert len(i)==1
v=list(map(float,i[0].findtext('pose').split())); assert abs(v[0])<1e-8 and abs(v[1]-y)<1e-8 and abs(v[5]-math.radians(deg))<1e-8,'World pose mismatch; do not run'
PY
cfg="$(ros2 pkg prefix auv_drift_control)/share/auv_drift_control/config/controller.yaml"
{
 date -Iseconds; echo "radius=$radius speed=0.5 requested_y=$dy requested_yaw_deg=$yaw"
 sha256sum "$WORLD_SDF" "$MODEL_SDF" "$cal" "$cfg"
 find src/auv_drift_control -type f \( -name '*.py' -o -name '*.yaml' -o -name '*.sh' \) -print0 | sort -z | xargs -0 -r sha256sum
} > "$root/$id.provenance.txt"
export AUV_RUN_DIR="$root"
exec bash src/auv_drift_control/scripts/record_run.sh arc "$id" "$radius" 0.5 "$cal"
