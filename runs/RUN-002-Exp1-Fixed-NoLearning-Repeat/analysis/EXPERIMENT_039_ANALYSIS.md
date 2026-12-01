# E039 — exact fixed-profile/no-learning repeat analysis

**Outcome:** completed at the preregistered three-valid-lap endpoint. `live-002` is the valid physical run. `live-001` remains preserved as a pre-motion infrastructure failure and is excluded.

## Validity and protocol audit

- Visible PAIRSim, Monza Low-Poly / Default / AV24-IAC; verified GUI GREEN before scoring. One excluded warm-up lap, then three scored laps.
- Same shared controller, initial profile, ISSE-002 ceiling, C2 projection, runtime governor, launch procedure and external monitor as E034. Centerline SHA-256: `d60aa0477f0dd11983478ae725b2e20bae64961bb18ed7a8caaad186f4887588`; ISSE-002 ceiling SHA-256: `a8df05fa5a38fbc32e000593084261a82e21a6570b511ca161af922da79d75b`.
- All four 724-bin memory snapshots (`lap_001` warm-up, then after scored laps 1–3) have exactly zero `v_mem_after - v_mem_before` in every bin. All five profile snapshots are unchanged. E034 and E039 initial `v_mem_before` arrays are bit-for-bit identical (max absolute difference 0).
- The external monitor recorded three valid completions and the planned endpoint only. No lateral warning, off-track event, pre-endpoint stop or telemetry timeout. The P95 <= 1.20 m criterion is an analysis screen, not an automatic stop. Edge-margin data are unavailable.
- Raw MCAP: 144,491,613 bytes. Export manifest reports all 16/16 requested topics with no missing signal topic. During motion, `/l2l/track_position`, `/l2l/risk`, `/l2l/attribution` and `/vehicle_data` ran at about 100 Hz, GNSS/IMU/INS at about 125 Hz, and `/vehicle_inputs` at 50 Hz.

## E039 lap results

| Scored lap | Time (s) | Mean actual speed (m/s) | Lateral P95 (m) | Maximum lateral error (m) | Speed RMSE (m/s) | Off-track |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 169.800 | 34.126 | 0.705 | 1.378 | 3.198 | 0 |
| 2 | 169.760 | 34.120 | 0.729 | 1.181 | 3.218 | 0 |
| 3 | 169.550 | 34.169 | 0.715 | 1.489 | 3.171 | 0 |

Three-lap cumulative time is 509.110 s. Lap 1 to lap 3 changes by only -0.249 s and mean actual speed by +0.043 m/s. The exact E034 fixed-control run was 169.620 / 169.810 / 169.670 s (509.100 s; +0.050 s from lap 1 to 3). Across the two independent fixed runs, cumulative time averages 509.105 s and the mean lap-1-to-lap-3 change is -0.100 s. This confirms a nearly flat no-learning control under this setup.

## Matched algorithm comparison

All six runs below share the exact initial 724-bin profile and fixed controller / ISSE-002 / C2 / runtime-guard / external-monitor setup. Each arm has two independent runs; values are descriptive, not inferential.

| Arm | Run | Lap times (s) | 3-lap cumulative (s) | Lap 1→3 (s) | Mean actual speed (m/s) | Mean P95 (m) | Mean speed RMSE (m/s) |
|---|---|---:|---:|---:|---:|---:|---:|
| Fixed | E034 | 169.620 / 169.810 / 169.670 | 509.100 | +0.050 | 34.143 | 0.711 | 3.204 |
| Fixed | E039 | 169.800 / 169.760 / 169.550 | 509.110 | -0.249 | 34.138 | 0.716 | 3.196 |
| M5 | E033 | 169.810 / 168.180 / 167.430 | 505.420 | -2.380 | 34.390 | 0.749 | 3.058 |
| M5 | E035 | 169.570 / 168.290 / 167.610 | 505.470 | -1.960 | 34.391 | 0.744 | 3.056 |
| RiskAdaptive .15 | E037 | 169.600 / 161.100 / 162.940 | 493.640 | -6.660 | 35.232 | 0.907 | 3.343 |
| RiskAdaptive .15 | E038 | 169.579 / 160.970 / 160.500 | 491.049 | -9.079 | 35.424 | 0.936 | 3.370 |

Two-run arm means: fixed 509.105 s cumulative / 34.140 m/s actual / 0.714 m P95; M5 505.445 s / 34.391 m/s / 0.746 m; RiskAdaptive .15 492.345 s / 35.328 m/s / 0.921 m. Relative to fixed, M5 is 3.660 s faster over three scored laps and RiskAdaptive .15 is 16.760 s faster. RiskAdaptive's mean P95 is 0.207 m above fixed and 0.175 m above M5; mean speed RMSE is also higher than M5. These are observed pace/tracking trade-offs, not a safety ranking. All six runs have zero off-track events and all whole-lap P95 values below 1.20 m; the edge-margin signal remains unavailable.

## Interpretation of the update pathway

The matched starting conditions and flat E034/E039 control weaken the explanation that ordinary warm-up or a faster initial profile alone caused RiskAdaptive's later-lap gain. Both RiskAdaptive repeats start within 0.02 s of the fixed-control first lap, then show a large change after the first scored update: E037/E038 lap-1-to-lap-2 times improve by 8.500/8.609 s and mean actual speed rises by 1.811/1.858 m/s. This is preliminary evidence of a learning-associated change under the matched setup.

The gain is front-loaded and its later evolution is not consistent: E037 slows by 1.840 s from lap 2 to lap 3 while E038 improves by 0.470 s. In the RiskAdaptive per-bin audit, the raw positive request sums after scored lap 1 are 4,604/4,750 m/s, while final VALID-bin net stored changes are 2,010/2,104 m/s. After scored lap 2, positive requests remain 2,684/2,618 m/s, but final VALID-bin net changes are only +70.8/+43.0 m/s; UNSAFE-bin changes are -8.5/-15.0 m/s. These are sums across bins, not physical accelerations. They show that a large raw request is not equivalent to a similarly large stored profile change.

The data do **not** identify the responsible transformation. `v_mem` snapshots occur after the shared profile pipeline; intermediate arrays after the write gate, smoothing, acceleration limiting, incident ceiling and C2 projection are not all retained. Likewise `v_mem - v_cmd` combines planner preview, constraints, cap, projection and governor; it is not a direct C2 loss. `v_cmd - v_actual` combines controller and plant response. Thus “RiskAdaptive becomes conservative after lap 1” is not yet demonstrated: raw requests remain large, while the mapped profile change and realized speed show diminishing or inconsistent returns.

The M5 mechanism audit gives a complementary explanation for slower learning. M5's reconstructed VALID-bin upward requests are much smaller (about 10.7/22.6/34.4 m/s in E033 and 11.8/23.7/35.6 m/s in E035 across scored updates), and its overlapping history, execution-support and tracking-quality terms attenuate updates. M5 retains lower lateral P95 and speed RMSE than RiskAdaptive, so it occupies a different speed/tracking point. The current evidence does not justify stacking more attenuation onto either learner.

## Decision

1. E039 confirms the second independent fixed-profile/no-learning control. Its pace is flat and closely reproduces E034.
2. Retain RiskAdaptive .15 as the leading **pace-oriented development candidate** and M5 as the **tracking-quality reference**. Neither is promoted as the final method.
3. Do not add another risk penalty, positive-update suppressor or expanded envelope. The next algorithm work should first make the existing profile pipeline observable per bin, then identify which operator binds in the low-risk straight and the two distinct warning corridors.
4. Continue with independent run-level replication at n=3 for the matched arms before formal claims. Preserve fixed control, all failed starts, E031 and all historical results. Do not tune from these same runs and call them validation.
5. Keep the hard monitor thresholds unchanged. A P95 screen and low sideslip do not prove track-edge clearance or safety.

## Files

- Parent preregistration and final manifest: `runs/E039-FixedProfile-NoLearning-ExactRepeat-ISSE002-MonzaLowPoly-20261128-001/`
- Valid run, raw MCAP and exports: `runs/E039-FixedProfile-NoLearning-ExactRepeat-ISSE002-MonzaLowPoly-20261128-001-live-002/`
- Preserved invalid no-motion startup: `runs/E039-FixedProfile-NoLearning-ExactRepeat-ISSE002-MonzaLowPoly-20261128-001-live-001/`
- Reproducible comparison script: `research_report/analysis/e039_balanced_screens.py`
- Run-level and by-lap tables: `research_report/tables/e039_balanced_run_summary.csv`, `research_report/tables/e039_balanced_arm_by_lap.csv`
- Comparison figure: `research_report/figures/e039_balanced_control_comparison.png`
