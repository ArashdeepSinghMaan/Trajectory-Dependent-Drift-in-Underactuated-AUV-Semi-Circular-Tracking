AUV SC-LOS completed experimental campaign
==========================================
Sources: res.zip (eight run01 + 17 m pilot); 2.zip (eight run02,
eight run03 + 16 m pilot); five newly supplied CSV/JSON/environment triplets.
31 recorded attempts, 30 evaluable terminal outcomes, 24 successful paths,
3 path departures, 3 endpoint misses, 1 interrupted. 82,957 logged samples
including 2,555 from interrupted R25_V05_run03 (80,402 evaluable samples).
Primary campaign: 25 attempts, 24 evaluable, 18 successful, 6 failed.
Follow-up: six successful observations, three each at 16 m and 17 m,
including the first exploratory trial for each. Exclude earlier development
pilots from the condition means. Retry R25_V05_run03_retry replaces the
interrupted attempt for the primary analysis; retain the interrupted record.
All ten distinct conditions have n=3 evaluable observations. Follow-up levels
were chosen after the initial results, not part of the original matrix.

Metrics and scope
-----------------
Spatial metrics: first forward passage on recorded path coordinate,
with endpoint interpolation and <=0.02 m arc-length spacing, matching
original package analyze.py. Trapezoidal integration of absolute outward CTE,
divided by covered span. Full-success metrics populated only for successful
complete arcs. 10 m covered mean is partial (~78.4%); 15 m has full angular
coverage but fails the 1 m endpoint tolerance. Max cross = maximum logged
sample, not continuous maximum. Terminal cross is signed and interpolated
at the final angular crossing; endpoint distance is at the last logged sample.
Time RMSE, IAE and angle metrics use recorded evaluation interval with
trapezoidal time weighting and finite adjacent samples only. Course and beta
undefined at low speed are excluded. Command saturation is time-weighted over
adjacent finite samples with command_applied == 1. It is demand saturation,
not observed joint saturation. Tail metrics: sample mean over final 30 s;
fin means exclude nonapplied terminal commands. Condition mean and sample SD
(ddof=1) use run-level values, not individual samples as independent trials.
Interrupted attempt excluded from all condition metrics. Failure covered-arc
metrics are not pooled with successful full-path metrics. Curvature plots
include the separately labeled follow-up conditions. Representative traces
are run01 for original conditions and pilot01 for follow-up conditions.

Audit and limitations
---------------------
All 31 logs match row counts, monotonic time and stamps; zero initial planar
velocity and yaw rate. Logged parameters agree except radius, speed and
output. ROS Jazzy, Gazebo 8.15.0 in environment logs. Actual fin feedback
absent; effective logging 16.64–16.67 Hz (configured 20 Hz). No recorded
per-run source/SDF hash; audit SHA256 refers to CSV only. Observed numerical
repeatability is not disturbance robustness. Observed outcomes: 15 m fails
3/3 and 16 m succeeds 3/3, at desired surge 0.5 m/s from rest. Do not infer a
universal minimum turning radius or monotonic feasibility without further
tests. Saturated yaw rate at 10–15 m is not a global bound; 16 m sustains
higher yaw rate with lower commanded fin angle. No causal conclusion about
stall or achieved joint deflection is established. Geometric path following
is not time-indexed trajectory tracking or localization drift.

Reproduce
---------
Requires Python, numpy, pandas, matplotlib. Extract res.zip and 2.zip into
one input directory with the five latest CSV/JSON/environment triplets (31
arc logs total, no development pilots). Flatten archive folder names if
needed; ensure matching sidecar filenames. Then run:
  python analyze_campaign.py INPUT_DIR OUTPUT_DIR
package_analysis_reference.py contains the original spatial/temporal helpers.
Script asserts expected completed campaign counts. PNG and vector PDF
figures are included. All condition summaries are also available as separate
primary and critical-radius tables. attempt_manifest.csv documents inclusion.
