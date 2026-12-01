# E041 exact-repeat analysis

## Outcome and repeatability

E041 completed its three preregistered scored laps at 169.900, 161.850, and 161.260 s, for 493.010 s cumulative. E040 was 492.550 s; the exact-repeat difference is +0.460 s (+0.093%). The four-decimal SHA-256 of the 724-bin pre-update memory matches exactly across E040 and E041 (`975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44`), and the incident-ceiling file, candidate source patch, and preregistered controller/safety configuration match.

E041 whole-lap lateral P95 values are 0.767/0.978/0.945 m (mean 0.896 m; maximum 0.978 m); maximum absolute lateral error is 1.615 m. Mean speed-tracking RMSE is 3.301 m/s. There were 0 off-track events, 0 samples at or above the unchanged 2 m warning, and the external monitor recorded the planned endpoint. The initial low-speed stability transient (`r_stability=1.115`, `v=0.167 m/s`) remained below the existing 5 m/s stability-stop gate and did not trigger a stop.

## Mechanism check

Pure-feasibility bins are defined post hoc as `r_feasibility >= 1` while each of tracking, boundary, stability, and actuator risk is below 1. Their per-lap state counts are:

- E040 scored lap 1: 53 pure-feasibility bins; UNSAFE/SATURATED/VALID=0/20/33.
- E040 scored lap 2: 81 pure-feasibility bins; UNSAFE/SATURATED/VALID=0/42/39.
- E040 scored lap 3: 57 pure-feasibility bins; UNSAFE/SATURATED/VALID=0/21/36.
- E041 scored lap 1: 61 pure-feasibility bins; UNSAFE/SATURATED/VALID=0/25/36.
- E041 scored lap 2: 77 pure-feasibility bins; UNSAFE/SATURATED/VALID=0/34/43.
- E041 scored lap 3: 57 pure-feasibility bins; UNSAFE/SATURATED/VALID=0/21/36.

No such bin was labeled UNSAFE in either separated-risk run. E038, under the earlier combined-risk attribution, had 58/84/79 corresponding bins and labeled all of them UNSAFE. The replication supports removal of this particular feasibility-only false-UNSAFE mode under the current setup. SATURATED is still conditional on persistent high-throttle shortfall, so not all pure-feasibility bins become SATURATED.

## Validity and execution note

The raw export contains the lap-0 warm-up and exactly three completed valid scored-lap summaries; the monitor recorded `planned_endpoint` after lap 3. PAIRSim briefly emitted a lap-4-start event before the pause took effect, but no lap-4 summary exists and no part of that incomplete tail enters the three-lap metrics. The monitor's wrapper signal did not fully terminate the isolated ROS launch group; after verifying the GUI was paused, the ROS launch process group and recorder were stopped with SIGINT and the bag was closed/exported. This runner-cleanup defect is documented for correction before the next run. The recorder exported 16/16 requested topics, and in-motion topic-rate medians were 100 Hz for track/risk/attribution/vehicle data, 125 Hz for GNSS/IMU/INS, and 50 Hz for vehicle inputs.

## Decision

E041 passes its preregistered repeat screen: all three scored laps completed, all whole-lap P95 values are below 1.20 m, cumulative time is within 1% of E040, no off-track or monitor stop occurred before the planned endpoint, the initial profile matches, and the pure-feasibility UNSAFE mode is absent. Retain RA-SF-001 as the frozen formal-comparison candidate, not as a proven superior or safe method. Pace and P95 are similar to the earlier RiskAdaptive 0.15 screens; the demonstrated mechanism effect is attribution correctness, not a meaningful speed gain. A fair ten-lap matched-profile ALIM comparison remains necessary.
