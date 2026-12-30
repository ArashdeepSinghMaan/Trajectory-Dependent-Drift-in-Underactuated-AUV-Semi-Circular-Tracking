# Final AUV supplementary validation
## Scope
The corrected path-relative initial-error tests (PR_R1.zip) replace the eight unsuccessful spawn-frame perturbation attempts; the earlier invalid logs remain excluded. The consolidated steering map (gh.zip) contains the original five unchanged CSVs plus three new trials. Do not double-count the original five. Each perturbation condition and fin magnitude has one run; these are descriptive observations, not statistical estimates of reliability. Fin tests use a fixed positive-first sign order. No inference of hydrodynamic stall, global physical optimum, or real-water performance is justified.

## Results
- Eight perturbation runs pass the preregistered local path-frame thresholds: |x| <= 0.005 m, |y - requested y| <= 0.005 m, heading error within 0.1 deg of the requested heading, planar speed <= 0.01 m/s and yaw rate <= 0.005 rad/s. All reach 100% of the semicircle angular progress. R15: one completed, three endpoint misses; R16: four completed. Completion requires endpoint distance <= 1 m, which is independent of RMS CTE.
- All eight calibration runs completed. Each positive/negative phase's final 20 s window spans 19.98 s with 334 samples and 100% finite actual-fin feedback. All pass prescribed speed and yaw steadiness criteria. Radius estimate = mean ground-speed magnitude / absolute slope of unwrapped ground-course angle. Directional means are averaged in magnitude, not treated as independent replicate experiments.
- The strongest sampled steady turn is at |fin|=0.20 rad: 0.03443 rad/s yaw rate, 14.54 m effective radius. At |fin|=0.261799 rad: 0.03078 rad/s, 16.26 m. The three refinement points (0.21, 0.22, 0.24 rad) are consistent with declining steering effectiveness.
- The eight perturbation records fix model/world/calibration/controller hashes; all controller parameters except radius, path start position/heading and output path are identical. Steering records share world and controller hashes, but the five original calibrations recorded the model-with-feedback-plugin hash and the three refinement calibrations recorded the corrected model hash. Reconstructing the two files byte-for-byte from the earlier provided dynamics_matrix.zip proves the only file difference is the added JointStatePublisher measurement plugin. Both groups had 100% finite feedback in the evaluation windows. Active simulator resource paths remain operator-recorded, not independently verified. The plots distinguish those provenance groups.
- The original five fin CSVs in gh.zip were independently byte-compared against auv_fin_map.zip and are unchanged.

## Reproduce
Unzip PR_R1.zip into a separate relative directory and gh.zip into a separate fin directory, then:
    python3 analyze_final_validation.py RELATIVE_DIR FIN_DIR .
    python3 verify_model_provenance.py dynamics_matrix.zip

Requires numpy, pandas, matplotlib (the plotting script uses the modern outside-legend location in Matplotlib).

## Metrics and figures
RMS CTE is sample-wise RMS of signed logged CTE over the recorded arc; maximum CTE is maximum absolute logged CTE. Endpoint distance is Euclidean distance to the reference semicircle endpoint in the path-relative coordinate frame. Fin-saturation fraction is the fraction of finite fin-saturation flags on applied-command logged samples; not fraction of physical time or measured actuator saturation. Perturbation path traces have been rigidly transformed into each reference frame for comparison. The CTE plot deliberately uses different vertical scale ranges for R15 and R16; note this in the caption. PDF figures are vector graphics.

## Publication limits
Use the evidence as sensitivity to path-relative initial errors, not external current robustness. The empirical narrowing of the radius operating region is for this simulator, fixed parameters, sweep conditions, endpoint tolerance, and controller only. Treat the sampled fin map as a steering characteristic and plausible explanation of tracking limitations, not proof of global minimal radius or causality. No paper should disclose local usernames or filesystem paths. Raw input archives retained separately.
