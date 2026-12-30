# AUV follow-up validation (separate from frozen primary campaign)
No ROS package rebuild or gain change required. These tools reuse the installed experiment node. Tested offline on supplied SDFs and previous CSVs; live ROS/Gazebo execution unverified. Stop Gazebo before modifying/restoring either SDF. Confirm the exact files loaded by the usual launch, including the model URI printed by the helper. Source the simulation overlay and then the controller overlay as needed. Keep the original dataset/calibration unchanged.

## Setup
```bash
cd ~/auv_drfit_control_ws
source install/setup.bash
export TOOLS="$HOME/auv_followup_tools"
export MODEL_SDF="$HOME/underwater_ws/dynamics_matrix/models/my_lrauv_modified/model.sdf"
export WORLD_SDF="$(ros2 pkg prefix --share surface)/worlds/control.sdf"
export CAL="$HOME/auv_drift_runs/cal_corrected.json"
```
If surface is not in this shell's overlay, resolve the path in your usual simulation terminal and export the actual absolute path here instead. If your launch is different, use its actual world. Check `ls -l "$MODEL_SDF" "$WORLD_SDF" "$CAL"` and verify the corrected +X vertical fin. All scripts assume the direct world include named `my_lrauv_modified` and a nominal start x=y=yaw=0, as in supplied surface world. They refuse unexpected world structure.

## Perturbations
Each row: with simulation stopped execute `python3 "$TOOLS/prepare_sdf.py" pose "$WORLD_SDF" Y YAW_DEG`, then start the usual simulation freshly, check odometry pose/twist, then execute `bash "$TOOLS/record_perturb.sh" ID R Y YAW_DEG`. Wait for Finished (including valid path departure/endpoint miss); Ctrl+C to terminate, stop simulator, then run `python3 "$TOOLS/check_run.py" "$HOME/auv_perturb_runs/ID.csv" Y YAW_DEG`. A failed initial-pose check is not evidence about the desired perturbation. Do not change the reference origin or heading. The helper starts every new pose from the original world backup (not accumulated offsets). The original world is restored before fin mapping.

| ID | R | Y | YAW_DEG |
|---|---:|---:|---:|
| P_R15_Yplus | 15 | 0.1 | 0 |
| P_R15_Yminus | 15 | -0.1 | 0 |
| P_R16_Yplus | 16 | 0.1 | 0 |
| P_R16_Yminus | 16 | -0.1 | 0 |
| P_R15_Hplus | 15 | 0 | 1 |
| P_R15_Hminus | 15 | 0 | -1 |
| P_R16_Hplus | 16 | 0 | 1 |
| P_R16_Hminus | 16 | 0 | -1 |

```bash
python3 "$TOOLS/prepare_sdf.py" restore-world "$WORLD_SDF"
```

## Fin map
Inspect `gz topic -l | grep joint_state` with simulation running. If the joint state is already available, use its actual topic rather than add a duplicate plugin. Otherwise stop simulation and run:
```bash
python3 "$TOOLS/prepare_sdf.py" enable-fin "$MODEL_SDF"
```
Restart simulation and run a separate bridge terminal (ROS Jazzy sourced):
```bash
gz topic -i -t /auv_drift/fin_joint_state
ros2 run ros_gz_bridge parameter_bridge '/auv_drift/fin_joint_state@sensor_msgs/msg/JointState[gz.msgs.Model' --ros-args -r /auv_drift/fin_joint_state:=/joint_states
```
In another terminal `ros2 topic echo /joint_states --once`. Confirm `vertical_fins_joint`, finite positions and simulation stamp. Ensure no competing joint-state publishers. With a fresh simulation and bridge for each test:
```bash
bash "$TOOLS/record_fin_map.sh" map_V05_D005 0.5 0.05
bash "$TOOLS/record_fin_map.sh" map_V05_D010 0.5 0.10
bash "$TOOLS/record_fin_map.sh" map_V05_D015 0.5 0.15
bash "$TOOLS/record_fin_map.sh" map_V05_D020 0.5 0.20
bash "$TOOLS/record_fin_map.sh" map_V05_D026 0.5 0.261799
```
Each test 260 simulated seconds: 90 neutral, 50 positive, 70 recovery, 50 negative. Fixed command steps intentionally bypass path-following yaw feedback/rate limiting. Surge PI unchanged. Monitor clearance; no geometric path-departure guard in calibration mode. Stop on contact or anomalous motion. Do not count interrupted runs as complete, do not overwrite them, and do not replace `cal_corrected.json`. `passed=false` can be valid for a small deflection. After first run check finite feedback before proceeding:
```bash
python3 "$TOOLS/check_run.py" "$HOME/auv_fin_map/map_V05_D005.csv"
python3 "$TOOLS/analyze_fin_map.py" "$HOME/auv_fin_map" "$HOME/auv_fin_map/response_summary.csv"
```
Analyze phase tail coverage, speed convergence, yaw steadiness, actual fin vs command, course rate and feedback availability; 95% finite feedback required by provisional usability flag. If missing, debug bridge/stamps before continuing. One trial per deflection, fixed sign order, possible transient/hysteresis effects. The sensor plugin changes model hash. Restore after stopping Gazebo (only if helper added the plugin):
```bash
python3 "$TOOLS/prepare_sdf.py" restore-fin "$MODEL_SDF"
```
Record exact actual runtime files and configuration; historical hashes cannot be reconstructed. The supplied OdometryPublisher configuration defaults to 2D, so do not interpret logged z/roll/pitch as independent physical depth/tilt validation. If available, record world pose separately and retain actual depth/tilt as separate diagnostics. Preserve all logs and backups, do not submit identifying paths to double-blind portal.
