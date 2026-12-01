# E037 analysis — historical-gain RiskAdaptive under the matched no-warm-up protocol

## Run validity and protocol

`live-002` is the valid real visible-GUI PAIRSim run. It used Monza Low-Poly / AV24-IAC, the shared Pure Pursuit + speed PID/feedforward controller, zero warm-up writes, the unchanged ISSE-002 cap, C2 projection, runtime stability governor, and the pre-registered 3 m lateral / 0.50 stability / 12 s telemetry stops. The independent monitor stopped at the planned three-valid-lap endpoint. All 16 requested topics were exported from a 135 MB MCAP. Topic rates during the run were approximately 100 Hz for track/risk/attribution/vehicle data, 50 Hz for vehicle inputs, and 125 Hz for GNSS/IMU/INS.

`live-001` is retained separately as `INVALID_STARTUP_MOVED_UNDER_RED`: the car moved before GREEN, so it is not included in performance statistics. The corrected `live-002` began moving only after GREEN was confirmed. No safety threshold or algorithm parameter changed between the two attempts.

## Scored results

| Valid lap | Time (s) | Cumulative (s) | Actual mean (m/s) | Mean planner command (m/s) | Mean memory (m/s) | Speed RMSE (m/s) | Lateral P95 / max (m) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 169.600 | 169.600 | 34.16 | 34.68 | 35.38 | 3.140 | 0.762 / 1.697 |
| 2 | 161.100 | 330.701 | 35.97 | 36.61 | 37.56 | 3.445 | 0.958 / 1.565 |
| 3 | 162.940 | 493.640 | 35.56 | 36.12 | 37.02 | 3.445 | 1.000 / 1.874 |

All three valid laps passed the pre-registered whole-lap P95 screen of 1.20 m; there were no off-track events, hard monitor stops, 2 m warning samples, or stability-risk stops. Maximum lateral error on lap 3 was 1.874 m, only 0.126 m below the monitor's warning level. Edge-clearance telemetry remains unavailable, so this is tracking error relative to centerline, not proven tire-to-boundary margin.

Lap 3 was 6.660 s faster than lap 1, and three-lap cumulative time was 493.640 s. The matched fixed-profile E034 run was 509.100 s cumulative; the two M5 runs were 505.420 and 505.470 s. Thus this single E037 run is descriptively 15.460 s faster than E034 and 11.805 s faster than the two-run M5 mean. E037's lap-1 time is almost identical to the fixed-profile lap 1 (169.600 vs 169.620 s), which reduces the initial-profile/warm-up explanation for its later gap. This is promising evidence for a learning-associated gain, but one E037 run cannot establish repeatability or superiority.

The tracking cost is measurable. E037 lateral P95 rises from .762 to 1.000 m, and speed RMSE rises from 3.140 to 3.445 m/s. M5's mean lap-3 P95 across E033/E035 is .738 m and its mean speed RMSE is 2.958 m/s. E037 lap 3 is faster (162.940 vs M5 mean 167.520 s) and its actual mean speed is higher (35.56 vs 34.59 m/s), but its whole-lap P95 is .262 m larger and speed RMSE .487 m/s worse. Both pass the existing screen; the differences are a speed/tracking tradeoff, not an unconditional win.

## Spatial gain ablation: E036 (.40) versus E037 (.15)

The two treatments share the matched no-warm-up setup; the preregistered factor is the low-risk log gain. In the first post-lap update over segments 273--289 (17 bins, approximately 2.18--2.32 km), E036 requested a summed +63.687 m/s and its final stored memory rose by +69.759 m/s. E037 requested +30.293 m/s and its final stored memory rose by +34.083 m/s. These sums are across bins and are not a vehicle acceleration. E037's final memory in these bins ranged 22.394--27.853 m/s, compared with 22.758--30.893 m/s in E036. The reduction in update magnitude is clear in the logged local request and stored profile.

On the first post-update crossing of s=2200--2240 m, E037 averaged 23.92 m/s actual and 25.22 m/s commanded, with local absolute lateral P95 1.56 m. E036 had 25.78/27.42 m/s and P95 2.05 m in the same interval; the two M5 crossings were about 23.21/23.17 and 23.05/23.17 m/s, with P95 .60 and .77 m. Over s=2280--2300 m E037 averaged 23.98/22.67 m/s and local P95 1.48 m; lap 3 had local P95 1.87 m. This is below the 2 m warning threshold but tracks less tightly than M5. E036's monitor-triggered lap is censored; its values after the 3.0165 m event are excluded from pre-stop corridor metrics.

After E037's second scored lap, segments 273--289 requested a net -1.921 m/s; the stored profile changed by -2.259 m/s across those bins. This shows that the risk-ratio law can respond downward after local risk/tracking evidence rises. After the third scored lap, raw net request in the same bins was +4.775 m/s, but 11/17 requests were negative and the final stored net change was only +0.174 m/s. This is consistent with spatially heterogeneous increases and decreases, not a global speed ramp.

## Update, projection, and execution diagnosis

For each valid lap, E037 mean (v_{mem}-v_{cmd}) was .704, .953, and .903 m/s; mean (v_{cmd}-v_{actual}) was .515, .633, and .558 m/s. M5's corresponding gaps were roughly .48--.71 and .35--.51 m/s. The first gap measures downstream planner/runtime reduction from stored memory to instantaneous command; it is **not** a pure C2 projection loss. The second measures command-to-vehicle shortfall under the shared controller and plant. E037 increased both reference and achieved speed, but those gaps and RMSE also rose.

The code applies attribution gating, spatial smoothing, an acceleration-profile limiter, bounds and selective constraints, the incident ceiling, and then the downward kinematic projection. Persisted rows contain the raw RiskAdaptive request and only the final stored memory; they do not record the profile after each stage. Therefore neither the request-to-memory delta nor the memory-to-command gap can identify a C2-only projection loss. CSRL/M4/M5 execution weights are distinct learner-side multipliers, while ISSE/C2/runtime governor act at other stages; their roles can still compound through a common command ceiling. A stage-by-stage binding log is needed before claiming which operator is redundant or removing it.

## Decision

- **Preliminary evidence:** the historical .15 gain produced substantially smaller local memory growth than .40 and completed three valid laps without the E036 lateral-stop event; E037 outpaced the matched fixed and M5 screens in this single run.
- **Tradeoff and unresolved risk:** lateral P95 and speed RMSE worsened with speed; lap-3 peak error approached the existing 2 m warning threshold; edge margin is unavailable. No stability stop occurred, but that does not prove boundary safety.
- **Not established:** repeatability; causal attribution of the lap-time gap to the learner alone; the relative contribution of each planner projection; whether M5's tracking attenuation provides a beneficial robustness margin under repeated runs.
- **Decision:** keep E037 as the leading simple development candidate, not a promoted final method. Repeat the exact .15 configuration as E038 under the same initialization/controller/safety protocol. Do not add a generic penalty or tune from this run. If E038 reproduces the pace gain and remains inside the same tracking/off-track gates, proceed to a matched multi-run comparison; otherwise investigate trajectory state and the stage-by-stage profile pipeline.

## Data integrity

Raw MCAP, all 16 topic exports, resolved parameters, full source diff, `v_mem/lap_001.csv` through `lap_004.csv`, monitor JSONL, GUI setup evidence, interventions, and frequency log are retained in this run directory. The companion analysis script and derived tables/figures live in `research_report/analysis/`, `research_report/tables/`, and `research_report/figures/`.
