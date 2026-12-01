# E040 screen analysis

## Outcome

E040 completed all three scored laps: 169.210, 161.710, 161.630 s; cumulative 492.550 s. The two original RiskAdaptive .15 runs average 492.345 s over the same three-lap window; E040 is +0.205 s (+0.042%) relative to that descriptive mean.

Mean whole-lap lateral P95 is 0.932 m (maximum across scored laps 1.823 m); velocity RMSE averaged 3.258 m/s versus 3.357 m/s for E037/E038. No off-track, >=2 m warning, or hard-stop event was recorded. This is one screen and is not a replicated performance claim.

## Mechanism audit

Across the three scored-lap snapshots, E038 has 58/84/79 segments with feasibility risk >=1 and all four physical-risk channels <1; every such segment is labeled UNSAFE and none SATURATED. E040 has 53/81/57 such segments, with 0 UNSAFE; the three snapshots label 20/42/21 as SATURATED and 33/39/36 as VALID. This supports that the classification change removed the specific false-UNSAFE mode in this run. It does not imply every feasibility-risk sample met the sustained-throttle SATURATED criteria.

Offline pipeline replay matches every E040 archived final-memory snapshot within 9.1e-5 m/s (CSV quantization). The raw request is large, and the acceleration-feasibility stage remains the largest profile change; therefore feasibility separation fixes a classification/attribution error but does not remove the separate smoothing and feasible-profile projection effects. The profile-time calculations are only a mathematical proxy, not measured lap time.

## Decision

E040 passes its preregistered three-lap development screen (no safety event, unchanged tracking screen met, cumulative time within the 1% tolerance, false-UNSAFE bins removed, and no pace collapse). Retain RA-SF-001 for one exact independent three-lap repeat; do not call it final until that repeat and a matched initial-profile ALIM comparison are complete.

Raw MCAP, monitor/frequency logs, initial GUI evidence, all 724-bin snapshots, and the source/configuration hashes remain in the run directory.
