# E034 — matched fixed-profile / no-learning control

**Status:** completed at the preregistered three-valid-lap endpoint. This is one paired screen, not a replicated performance claim.

## Protocol and integrity

The first live attempt (`live-001`) was invalid: the car moved under a RED flag before the immediate-GREEN helper ran. The monitor safely paused it; that attempt and its MCAP are retained and excluded. `live-002` is the preregistered control. A fresh visible PAIRSim GUI was verified for Monza-LowPoly / Default / AV24-IAC, with Hot Start enabled, Pitlane and Test Mode disabled. Recorder, topic-frequency logger and external safety monitor were ready before the verified immediate-GREEN transition.

E034 used the same controller, initial curvature-derived profile, GUI startup, incident ceiling, kinematic projection, stability governor, and external safety thresholds as E033. The initial 724-bin `v_mem` arrays match E033 exactly (max absolute difference 0). E034 set `update_rule=fixed`, `memory_policy=fixed`. Four lap-boundary `MemoryUpdate` records each have zero per-segment change (max absolute delta 0 m/s); all five published profile snapshots are identical. No threshold was changed.

Warm-up lap 0 was invalid for scoring (182.670 s; P95 0.920 m). The external monitor observed exactly three valid laps and paused at its planned endpoint. All 16 requested ROS topics were recorded and exported. There were no lateral warnings at the 2 m warning threshold, no off-track events, no external safety stop before the planned endpoint, and no telemetry timeout. The P95 criterion of 1.20 m was a screen, not an automatic stop.

## Valid-lap results

| Valid lap | Lap time (s) | Mean actual speed (m/s) | Mean reference (m/s) | Tracking RMSE (m/s) | Lateral P95 (m) | Lateral max (m) | Off-track |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 169.620 | 34.163 | 34.671 | 3.172 | 0.714 | 1.403 | 0 |
| 2 | 169.810 | 34.111 | 34.615 | 3.219 | 0.721 | 1.355 | 0 |
| 3 | 169.670 | 34.154 | 34.647 | 3.220 | 0.698 | 1.392 | 0 |

Mean lap time was 169.700 s; cumulative time was 509.100 s. Lap 1 to lap 3 changed by +0.050 s. Mean actual speed varied by only 0.052 m/s across the three scored laps. The static memory-to-reference gap averaged 0.705, 0.704 and 0.701 m/s; reference-to-actual gap averaged 0.509, 0.504 and 0.494 m/s. These are aggregate gaps, not pure projection-loss or controller-causality measures.

## Matched screen against E033/M5

E033 and E034 used bitwise-identical initial 724-bin memory arrays and both made zero warm-up writes. E033 M5 scored 169.810 / 168.180 / 167.430 s (cumulative 505.420 s); actual mean speed rose 34.115 to 34.606 m/s and RMSE fell 3.194 to 2.949 m/s. E034 no-learning scored 169.620 / 169.810 / 169.670 s (cumulative 509.100 s); mean actual speed remained about 34.1 m/s. Thus E033 was 0.190 s slower on the first valid lap, then 1.630 s and 2.240 s faster on laps 2 and 3; its three-lap cumulative time was 3.680 s lower. E033 P95 values (0.761 / 0.738 / 0.747 m) were slightly higher than E034 (0.714 / 0.721 / 0.698 m), but all were below the unchanged 1.20 m screen and neither run had off-track events.

This is preliminary evidence that lap-to-lap profile updates contribute to the E033 improvement rather than ordinary warm-up alone: with the same initial profile and warm-up procedure, frozen memory did not show a comparable trend. It does not establish that M5's tracking multiplier is the causal ingredient; it only contrasts M5 with zero learning while ISSE-002, C2, the stability governor and the shared controller remain present. One run per arm cannot establish repeatability or statistical significance.

M5 stored updates after completed laps were mixed, not uniformly positive. Across 724 bins, positive / negative-absolute / net sums were 89.860 / 87.539 / +2.321 m/s after lap 1, 66.925 / 52.954 / +13.971 after lap 2, and 64.221 / 37.359 / +26.862 after lap 3. E034 has zero for all three quantities at every boundary. The positive and negative channels are both active; the increasingly positive net balance coincides with realized speed growth in E033, but their relationship is not yet causal proof.

## Decision and next experiment

Keep M5 as the leading development candidate, not as a promoted final method. Do not add another generic risk penalty. The next experiment is an exact independent M5 repeat (E035) with the same fixed initial profile, warm-up semantics, controller, cap, projection, governor and monitor. No parameter changes will be made before that repeat. If the trend fails to recur, investigate run-to-run plant/controller state and then compare the simpler original RiskAdaptive rule under the same matched warm-up protocol before retaining any extra CSRL/C3/M4/M5 weighting.

## Reproducibility paths

- Parent preregistration/config: `runs/E034-FixedProfile-NoLearning-ISSE002-MonzaLowPoly-20261128-001/`
- Valid live run and raw MCAP: `runs/E034-FixedProfile-NoLearning-ISSE002-MonzaLowPoly-20261128-001-live-002/`
- First invalid RED-flag setup attempt (preserved, excluded): `runs/E034-FixedProfile-NoLearning-ISSE002-MonzaLowPoly-20261128-001-live-001/`
- Exported lap summaries: `analysis/lap_summary.csv`, `analysis/lap_safety_summary.csv`
- No-op memory proof and exported raw streams: `analysis/segment_memory.csv`, `analysis/timeseries/`
- Matched comparison and figure: `research_report/tables/e033_e034_*.csv`, `research_report/figures/e033_e034_matched_control.png`
