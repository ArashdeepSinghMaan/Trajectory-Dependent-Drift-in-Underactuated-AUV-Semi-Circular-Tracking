AUV SC-LOS formal campaign — analysis snapshot before one retry
=============================================================
Sources: res.zip (eight run01 + 17 m pilot); 2.zip (eight run02,
eight run03 + 16 m pilot). Formal runs only in condition summaries;
exploratory pilots excluded. No earlier pilot data pooled.
24 formal attempts, 23 evaluable terminal outcomes (17 completed, 3
path departures, 3 endpoint misses), 1 interrupted (R25_V05_run03).
The 25 m / 0.5 m/s group therefore has n=2 evaluable repetitions.
Keep the interrupted attempt and acquire R25_V05_run03_retry.
Do not describe its interruption as path-following failure.

Metrics and scope
-----------------
Spatial metrics: first forward passage on the recorded path coordinate,
with endpoint interpolation and <=0.02 m arc-length spacing, matching
the original package analyze.py. Integrate absolute signed outward CTE
by trapezoid; divide by covered span. Full-success spatial metrics are
only populated for completed paths with full coverage. The 10 m run's
covered spatial mean is partial; the 15 m run has full angular coverage
but failed the 1 m endpoint acceptance criterion. Neither is a successful
full-path result. Max cross is maximum logged sample (not an interpolated
or continuous-time maximum). Terminal cross is signed and interpolated
at final angular crossing, when present. Endpoint distance is measured
at last logged sample, which can be after angular crossing and thus can
vary with logger/termination timing. Time RMSE, IAE and angle metrics
use the recorded evaluation interval; trapezoidal weighting, finite
adjacent samples only. Course/sideslip undefined at low speed are excluded.
Command saturation is time-weighted over adjacent logged samples with
command_applied == 1 and finite flags. This is controller demand saturation,
not measured joint saturation. Tail metrics are sample means over final
30 s; fin means exclude nonapplied terminal commands.
Condition means and sample SD (ddof=1) use run-level metrics, not samples
as independent trials. Interrupted attempt excluded from condition means.
For failed conditions, the covered-arc metrics describe their failed
outcomes only; their values are not pooled with successful full-path ones.
All figures show formal runs only unless explicitly marked exploratory.
The curvature transition figure uses a log scale to reveal large changes
and distinguishes failure, partial coverage, and single exploratory points.

Audit
-----
All 26 logs match recorded row counts, strictly increasing times and
stamps, zero initial planar velocity and yaw rate; logged parameters match
except radius, speed, output. ROS Jazzy and Gazebo 8.15.0 in environment logs.
Fin feedback absent. Effective logging ~16.64–16.67 Hz; nominal 20 Hz.
No logged per-run source/SDF hash. SHA256 in audit refers to CSV file only.
Nearly deterministic numerical repeatability, not disturbance robustness.
16 m success is one exploratory trial; no hard minimum radius established.
Observed saturated yaw rate at 10–15 m is not a global physical bound;
16 m sustained higher yaw with smaller commanded fin angle. Separate
actuator mapping and measured joint angles needed for physical conclusions.

Reproduce
---------
Requires Python, numpy, pandas, matplotlib. Extract res.zip and 2.zip into
one input directory (only these two archives), then:
  python analyze_campaign.py INPUT_DIR OUTPUT_DIR
package_analysis_reference.py contains the original spatial and temporal
utility functions. The current script groups all evaluable attempts; if a
retry is added it will count 3 evaluable and 4 total attempts at R25 V05.
Review attempt IDs before interpreting any additional runs.
PNG and vector PDF versions of figures supplied.
