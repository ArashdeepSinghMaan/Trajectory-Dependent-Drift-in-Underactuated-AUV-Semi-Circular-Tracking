# AUV drift-control research package — v0.1

Candidate SC-LOS controller and experiment tooling for the supplied modified MBARI Tethys. **No changes to your existing simulation or `surface` package.** ROS 2/Gazebo live validation is still required; the container has no ROS installation. Offline unit tests are included.

## 1. Why the old tests failed

See `analysis/baseline_metrics.csv` for the 12 original logs. RMSE is time-sampled actual versus time-indexed reference, not geometric cross-track RMSE. The logs have unequal durations, incomplete reference paths and one backwards time reset; do not use them as a fair controller comparison. The 1 m circle at 0.02 m/s starts at (1,0) with tangent ~90°, while the AUV starts at (0,0) facing +X. PID source explicitly disables yaw. Backstepping circular output is continuously saturated but yaw is essentially unchanged, and the damping signs in that controller are inconsistent with its negative derivative convention. Feedback PID log provenance cannot be established from filename alone.

**Critical model check:** both archived vertical-fin LiftDrag blocks specify `<forward>-1 0 0</forward>`; the horizontal fin specifies +X. Gazebo Sim 8 LiftDrag returns without applying lift/drag when forward dot velocity <= 0. Positive surge may therefore produce no yaw-fin force, even with full deflection. This is a strong hypothesis, not a runtime-confirmed diagnosis. The `surface` world `control.sdf` points at an absolute `dynamics_matrix/models/my_lrauv_modified` directory, so inspect the actual loaded model, not merely a similarly named package copy. There are SDF differences between archives. The model also has +X fin offsets and nonlinear stall (`alpha_stall=0.17` rad); do not assume the nominal lever arm/sign or linear torque inversion is correct. The two archives' launch interfaces differ; use your known-working bridge and check actual ROS topic names.

References: Gazebo Sim 8 source https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/lift_drag/LiftDrag.cc ; Fossen, Pettersen, Galeazzi, *Line-of-Sight Path Following for Dubins Paths with Adaptive Sideslip Compensation of Drift Forces*, DOI 10.1109/TCST.2014.2338354. This package uses measured sideslip, not their adaptive observer or a claimed new stability theorem.

## 2. Build (one time)

Unzip into `~/underwater_ws/src` so `src/auv_drift_control/package.xml` exists. In a sourced ROS terminal:

```bash
cd ~/underwater_ws
rosdep install --from-paths src/auv_drift_control --ignore-src -r -y
colcon build --symlink-install --packages-select auv_drift_control
source install/setup.bash
```

Start your existing Gazebo launch as usual in another terminal (e.g. `ros2 launch surface comb_new_launch.py` **only if that is your working launch**). Stop every old controller, reference generator and actuator publisher except the bridge. Reset/restart world before each trial; initial pose expected (0,0,-2), yaw=0, nearly stationary. The package does not spawn, reset or modify the simulation. Ensure the arena is clear. Keep pitch fin neutral via initial reset; no depth controller is supplied. Stop on excessive tilt or depth change. Check:

```bash
ros2 topic info -v /my_lrauv_modified/submarine/odometry
ros2 topic info -v /my_lrauv_modified/propeller/thrust
ros2 topic info -v /my_lrauv_modified/submarine/yaw/fin/pos
ros2 topic echo /my_lrauv_modified/submarine/odometry --once
```

Default input assumes odometry twist in child/body frame; check frame IDs and compare pose derivatives to rotated velocity. If the bridge publishes world-frame twist, use `twist_frame:=world` consistently for calibration and arcs. Odometry header stamp is the experiment time base; duplicate timestamps are ignored, backwards jumps abort. No `/clock` bridge is required for this design. Wall-clock watchdog aborts when odometry stops for 2 s; do not pause midrun. Actual joint feedback is optional `/joint_states` (JointState, `vertical_fins_joint`); if your bridge does not supply it, log field is NaN, never fabricated. If available, bridge model joint state to ROS JointState and remap the `joint_topic` parameter as needed (via direct `ros2 run`). The existing `surface` launch shown in the archive does not bridge joint state.

## 3. First run: calibration only

```bash
cd ~/underwater_ws
source install/setup.bash
bash src/auv_drift_control/scripts/record_run.sh calibration cal_original
```

This executes a speed PI controller targeting 0.5 m/s. Neutral 45 s; +0.12 rad 25 s; neutral 15 s; -0.12 rad 25 s. It saves measured state and commands, then zeros both commands and prints a completion message. Ctrl+C after completion; reset Gazebo before the next run. The JSON reports median speeds and yaw rates of the last 40% of each pulse, `passed`, sign and empirical yaw-rate/fin gain. Passing requires speed >=0.25 m/s on all three tail phases, opposite signed rates after neutral-bias subtraction, and magnitude >=0.004 rad/s for each pulse. These are engineering screening thresholds, not a proof of full authority or gain validity. Check joint response, yaw sign and actual speed visually/quantitatively too.

If `passed:false`, **do not tune gains or run the arcs**. Send the CSV/JSON/environment log. Check whether the actual fin moves and whether the ROS bridge is subscribed correctly. If it moves but does not turn, inspect the active SDF:

```bash
python3 src/auv_drift_control/scripts/check_sdf.py ~/underwater_ws/dynamics_matrix/models/my_lrauv_modified/model.sdf
```

Only if calibration fails and after confirming your active model and Gazebo version, test the following separate candidate configuration:

```bash
MODEL=~/underwater_ws/dynamics_matrix/models/my_lrauv_modified/model.sdf
python3 src/auv_drift_control/scripts/check_sdf.py "$MODEL" --candidate "$MODEL.candidate"
# Inspect diff before deciding to install candidate; preserve original.
diff -u "$MODEL" "$MODEL.candidate"
# If you choose to test the change, back up, then install and restart Gazebo:
cp "$MODEL" "$MODEL.before_drift_test"
cp "$MODEL.candidate" "$MODEL"
```

The only candidate edit is the vertical-fin LiftDrag forward vector from -X to +X. It is not automatically applied and may not be sufficient. Record model hash `sha256sum "$MODEL"`, version and world hash for each campaign; repeat calibration as `cal_corrected` after reset. If you modify the plant, report this as the final corrected model and don't mix the old-model results into the new study. If yaw authority remains absent, inspect actual fin joint state, link motion, controller plugin, joint axis, bridge topic and force application before proceeding.

## 4. Baseline arc (after calibration pass)

Reset the simulation; use the passed JSON (replace name if using original model):

```bash
bash src/auv_drift_control/scripts/record_run.sh arc R10_V05_pilot 10.0 0.5 "$HOME/auv_drift_runs/cal_corrected.json"
```

Or manually run the executable with ROS parameters:

```bash
ros2 run auv_drift_control experiment --ros-args -p mode:=arc -p radius:=10.0 -p speed:=0.5 -p output:=$HOME/auv_drift_runs/R10_V05_pilot.csv -p calibration_file:=$HOME/auv_drift_runs/cal_corrected.json
```

Use unique file names; overwrite is forbidden. The node keeps publishing zero after finish until Ctrl+C. Completion means crossing the 180° angular progress with endpoint distance <=1 m. Timeout, endpoint miss, excessive lateral departure, clock reset, invalid pose, out-of-plane motion or missing odometry are failures, not omitted trials. On Ctrl+C while moving, ROS shutdown may prevent the last zero publish; use the simulator stop/reset or explicitly publish zero and verify it before another trial. Terminal CSV row has `command_applied=0` for its computed command; actual shutdown output is zero. Logging is built in, so no second ROS logger needed.

## 5. Controller design and definitions

For CCW, center (0,R) and tangent start yaw 0; clockwise supported with direction -1. Reference progress is the continuously unwrapped angular projection, clipped to [0,pi], not wall time. The nominal time-indexed reference is also logged separately for lag (`along_time`, `cross_time`). Closest-point along error `along` is nearly zero in the interior by construction, not a measure of temporal lag. Signed `cross` is outward positive for both directions. `speed` is desired body surge, while nominal geometric reference speed is the same numeric setting; measured ground speed may differ due to sway. Consequently V/R is nominal curvature demand, not exact actual yaw rate during a transient. Initial acceleration from rest is included in all runs. Nominal duration pi R/V is not the completion deadline; timeout is 2.5 times nominal.

- beta = atan2(v,u), chi = wrap(yaw+beta), undefined at ground speed <0.03 m/s; logged NaN.
- chi_cmd = tangent + direction atan2(cross,lookahead). Outward deviation demands inward course correction.
- psi_cmd = chi_cmd - filtered, bounded beta. Below steering threshold beta compensation is disabled.
- r_cmd = clip(direction V/R + heading_kp wrap(psi_cmd-yaw), +/-r_max).
- Thrust = clip(6.2282 V² + PI(V-u), 0, 2.5 N). The quadratic drag feedforward is nominal; sway/fin drag and unmodeled dynamics are handled by feedback within limits.
- Steering = sign * clip(scale * [r_ff / calibrated_yaw_gain + PI(r_cmd-r)], +/-0.261799 rad), with scale = clip(cal_speed/u,0.5,2). Fin rate limited to 0.15 rad/s in arc mode, neutral below u=0.12 m/s. PI antiwindup and rate back-calculation included. Calibration is a deliberate step input, not rate-limited, to identify the response.

Ideal course following yields cross-dot = -U cross/sqrt(lookahead²+cross²) for the circular interior, providing local geometric convergence if the course is tracked. This is not a proof of closed-loop dynamic stability for the real Gazebo AUV. There is no direct sway actuator and no dependence on the unverified yaw inertia or nominal fin lever arm. Gains are initial engineering values and must be checked on a pilot before freezing. Saturation flags distinguish clipping and rate limiting. At nominal 2.5 N limit and quadratic surge drag alone, u_eq≈sqrt(2.5/6.2282)=0.634 m/s. 0.7 m/s may be physically infeasible under that common limit; do not increase the limit silently.

## 6. Experiment campaign (after pilot review)

Paper's illustrative OFAT design: R=5,10,15 m at V=0.5 m/s; V=0.3,0.5,0.7 m/s at R=10 m. The baseline overlaps, so 5 unique conditions x 3 repeats = 15 runs. If the 0.7 m/s pilot is unreachable, document infeasible or revise to a feasible predeclared level e.g. 0.6 m/s **before freezing the final campaign**. Do not claim the measured speed equals target; use measured speed. Full 3x3 factorial is an optional extension (27 runs) for interaction analysis. `analysis/run_matrix.csv` lists planned runs, not observations.

After pilot, freeze the controller version, gains, calibration JSON, active SDF/world hashes, initial state, actuator limits, bridge/version, logging and current settings. Reinitialize the world each run. Preserve failures. Keep direction +1 and no changes to external environment for primary campaign. No retuning per radius/speed. Do not mix pilot and final runs in the analysis directory. Three repetitions are a repeatability check, not sufficient to establish general statistical significance. Do not claim robustness to ocean currents or actual hardware.

## 7. Analysis

```bash
ros2 run auv_drift_control analyze "$HOME/auv_drift_runs" --out "$HOME/auv_drift_analysis"
```

Or analyze a single file. Use a separate directory for final campaign only; the analyzer groups by radius/speed/direction, not model revision, so the operator must ensure all inputs are from the same frozen campaign. Sidecar JSON contains parameters/status. Outputs: `run_metrics.csv`, `condition_summary.csv`, per-run trajectory, progress, actuator plots, calibration plots, uniform arc-length CSV, radius/speed sensitivity plots, rejected input list if applicable. Spatial integration uses first forward progress, ignoring recrossings, with 0.02 m grid and linear interpolation. Full-path metrics require completed status and near-full coverage; incomplete runs report partial coverage and partial area instead. Time metrics are trapezoid-weighted. Saturation is command-based, not actual joint saturation. Endpoint passage is interpolated using neighboring logged points; resolution is limited by odometry/logging rate. Temporal metrics include all available logged samples; course metrics omit undefined intervals. Cross-track time RMSE is geometric CTE sampled in time, not time-indexed position RMSE. Groups show mean/sample SD of completed runs and counts including failures. Avoid comparing groups with different controller calibration/configs. Contact events are not bridged/logged in the supplied setup; optionally record a simulator log or rosbag separately.

Send the first calibration CSV, JSON and environment text, active SDF/world hashes, plus the baseline pilot files if calibration passes. We will decide the next step from measured authority, speed, sideslip and error rather than assume controller performance. Final paper results must come from the new simulations, not the synthetic test.

## 8. Verification performed here

`PYTHONPATH=. pytest -q test` — geometry both directions, outward correction, angle identity, bounds and antiwindup, spatial integration, synthetic yaw plant; 5 tests passed. Python syntax compiled and shell script syntax checked. Candidate SDF tool tested on a copy. ROS2 runtime, Gazebo, bridge, physical gain and actual joint feedback are not verified here. `maintainer@example.org` in package metadata is a placeholder; replace for publication. No license is assigned to your original simulation; this package contains new source only.
