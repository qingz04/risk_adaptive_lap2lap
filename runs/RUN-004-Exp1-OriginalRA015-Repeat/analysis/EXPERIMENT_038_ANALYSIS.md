# E038 analysis — exact independent repeat of matched RiskAdaptive .15

## Validity and protocol

- Valid physical run: `live-002`, real visible PAIRSim 8.3.4, Monza Low-Poly, Default/AV24-IAC, Hot Start, GREEN verified before scoring; one simulator process.
- Exact E037 treatment: RiskAdaptive, selective memory, nominal/low-risk log gain .15, risk target .50, epsilon .02, lateral target .75 m, 8 m bins, initial 15 m/s, curvature bootstrap 8 m/s², `use_warmup_lap=false`, 1800 rpm downshift, identical shared Pure Pursuit + speed PID/feedforward, ISSE-002 cap, C2 projection, runtime stability governor and unchanged external monitor.
- Initial 724-bin memory equals E037 and E034 exactly (maximum mismatch 0); incident speed-ceiling JSON SHA-256 is identical to E037: `a8df05fa5a38fbc32e000593084261a82e21a6570b511ca161af922da79d75b1`.
- Warm-up lap 0: 182.590 s, invalid for scoring; `WARMUP=724`, memory update 0/724. Three scored laps followed.
- `live-001` is retained as an invalid startup attempt: monitor/logger processes disappeared before the warm-up boundary; manually paused, 0 valid laps, no memory update. The exact OS cleanup cause remains unknown. `live-002` used separate persistent managed process sessions and an instrumentation watchdog; all remained up through the planned endpoint.
- The independent monitor paused at three valid laps, not a safety threshold. Limits were unchanged: lateral stop 3 m; lateral warning 2 m; stability risk .50 above 5 m/s; telemetry timeout 12 s. Raw MCAP is 135 MB; all 16/16 topics exported, no missing topics. Topic rates while moving were ~100 Hz for track/risk/attribution/vehicle data, 50 Hz vehicle inputs, 125 Hz GNSS/IMU/INS.

## Primary results

| Scored lap | Lap time (s) | Cumulative (s) | Actual mean (m/s) | Actual max (m/s) | Command mean (m/s) | Memory mean (m/s) | Speed RMSE (m/s) | Lateral P95 / max (m) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 169.579 | 169.579 | 34.157 | 63.724 | 34.660 | 35.363 | 3.179 | .691 / 1.506 |
| 2 | 160.970 | 330.549 | 36.015 | 65.177 | 36.654 | 37.622 | 3.497 | 1.105 / 2.129 |
| 3 | 160.500 | 491.049 | 36.100 | 67.562 | 36.627 | 37.606 | 3.434 | 1.012 / 1.526 |

All three P95 values passed the 1.20 m analysis screen; off-track=0, no hard stop, all topics present. Lap 1-to-3 improved by 9.079 s. The 2 m warning is not the hard stop: monitor logged 65 samples on lap 2, 30 samples over s=3833.1--3837.9 m (peak 2.0985 m) and 35 samples over s=5059.1--5067.5 m (peak 2.1288 m). There was no edge-clearance signal.

## Exact repeat against E037 and matched references

E037: 169.600/161.100/162.940 s, cumulative 493.640 s. E038 differs by -0.021/-0.130/-2.440 s per scored lap; E038 cumulative is 2.591 s lower. The two-run RiskAdaptive .15 mean cumulative time is 492.345 s (run-level n=2). Both candidates' first valid laps match each other and E034 fixed/no-learning (169.589 s candidate mean vs 169.620 s fixed), making a preloaded profile explanation unlikely under this matched zero-warm-up protocol. Both candidate runs improve strongly after the first learner update.

Across the two RiskAdaptive runs, mean P95 by scored lap is .727/1.031/1.006 m, compared with M5 E033/E035 means .748/.753/.739 m and fixed E034 .714/.721/.698 m. The candidate is faster but tracks less tightly after the first lap. Candidate mean speed RMSE is 3.159/3.471/3.439 m/s versus M5 3.183/3.031/2.958 m/s. Candidate mean cumulative is 13.101 s below the two-run M5 mean (505.445 s) and 16.756 s below the one-run fixed E034 control (509.100 s). These are descriptive comparisons with only n=2 candidate, n=2 M5, and n=1 fixed control; no inferential superiority or safety claim.

## Spatial attribution around repeated risk windows

Lap 2 E038 warnings occur in two distinct corridors. At s=3825--3845 m, mean actual speed is 19.289 m/s vs command 20.798 (1.509 m/s under command); tracking-risk P95=.175, actuator-risk P95=.691, stability-risk max=0, max |beta|=.0198 rad. E037's same window had P95 |e_y|=.892 m, actual 19.668 vs command 19.230, and actuator-risk P95=.547. This supports an execution-shortfall/tracking association, not a spin signature.

At s=5050--5075 m, E038 mean actual is 27.961 vs command 27.764 m/s; lateral P95=2.122 m, tracking-risk P95=.180, stability-risk max=0, max |beta|=.0034 rad. E037's same window had P95 1.049 m. This is a large geometric path deviation despite close speed tracking and very small sideslip. The track edge is not instrumented, so it does not establish whether the vehicle remains within usable pavement. These two signatures argue against using a single scalar `r_max` as a causal explanation for all lateral warnings.

## Learner request vs stored update

| Update after scored lap | Scope | Raw request sum (m/s over bins) | Final stored delta (m/s over bins) | Positive/negative final bins |
|---:|---|---:|---:|---:|
| 1 | VALID (659) | +4712.258 | +2104.298 | 584 / 31 |
| 1 | UNSAFE (65) | 0 | -2.482 | 0 / 30 |
| 2 | VALID (632) | +2487.228 | +42.953 | 94 / 198 |
| 2 | UNSAFE (92) | 0 | -15.004 | 0 / 50 |

Per-bin raw update request and final memory are separated by common operations; the large change in aggregate does not isolate the incident ceiling, acceleration limiter, spatial smoothing, C2 projection or attribution. The published means after lap 2 to 3 nearly plateau at 42.32 to 42.36 m/s, while the vehicle is slightly faster on lap 3, indicating that a global memory mean alone does not explain spatial lap-time gains.

## Decision and next step

E038 reproduces E037's post-update pace trend with nearly identical first-lap performance and confirms that low-risk RiskAdaptive .15 is a credible simple candidate for further paired evaluation. It also reveals repeat-to-repeat variation in local tracking: E038 crosses the 2 m warning while E037 does not; RMSE exceeds M5 on the later laps. Retain M5 as the tracking-quality reference; do not claim a dominant or safer candidate. Do not change the algorithm or any safety limit based on two repeats.

Next experiment: exact E034 fixed-profile/no-learning repeat, to balance the control arm to n=2 with the same profile, warm-up exclusion, GUI/monitor, controller and safety conditions. Then perform a balanced run-level comparison (at least three independent runs per arm if resources allow) and add stage-level memory/profile logging before any further mechanism changes.
