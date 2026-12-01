# E038 preregistration — exact independent repeat of the E037 RiskAdaptive screen

## Question

Does the matched no-warm-up RiskAdaptive `.15` setting reproduce E037's lap-to-lap pace gain while meeting the same existing tracking/safety screen?

## Hypothesis and prediction

E037 completed laps at 169.600 / 161.100 / 162.940 s, with whole-lap P95 lateral errors .762 / .958 / 1.000 m and zero off-track. Its first valid lap matched the fixed-profile E034 control within .020 s, while the next laps were substantially faster. If the learner effect is repeatable, E038 should improve its later valid laps from a similar first-lap pace and show a lower three-lap cumulative time than the fixed E034 reference without exceeding the existing 1.20 m whole-lap P95 eligibility screen or triggering any unchanged monitor stop. No exact effect size is assumed.

## Treatment and frozen settings

Exact E037 treatment and launch parameters: `update_rule=risk_adaptive`, `memory_policy=selective`, `risk_adaptive_log_gain=.15`, `risk_adaptive_low_risk_log_gain=.15`, target risk=.50, lateral target=.75 m, 8 m segments, initial speed=15 m/s, curvature bootstrap=8 m/s², `risk_adaptive_use_warmup_lap=false`; same corrected Monza-LowPoly centerline, AV24/IAC, initial profile, Pure Pursuit + speed PID/feedforward controller, downshift=1800 rpm, ISSE-002 cap, C2 projection, stability governor, simulator scenario, start procedure, and complete recorder/export set.

No controller, profile, learner, projection, governor, or threshold parameter may change after preregistration. The external monitor remains lateral=3 m, warning=2 m, stability risk=.50 above 5 m/s, telemetry timeout=12 s; planned stop after three valid laps. Require P95<=1.20 m on each valid lap, no off-track, and all 16 requested topics.

## Procedure

Use the existing single visible PAIRSim process only. Start a fresh Monza Low-Poly scenario. Verify the monitor, topic-rate logger, rosbag and learning stack are live before vehicle motion. Drive then immediately select/verify GREEN; preserve any invalid startup as a separate attempt and do not include it in metrics. Complete one warm-up lap with learning disabled and three valid scored laps. Let the independent monitor pause at three valid laps or at the existing hard stop. Preserve original MCAP, all exports, screenshots, frequency logs and interventions.

## Analysis and decision

Compare lap time and cumulative time, mean actual/reference/memory speed, memory-to-command and command-to-actual gaps, P95/max lateral error, speed RMSE, beta/yaw/stability/actuator/feasibility channels, warning/stop status, local segment updates at 273--289 and 2.2--2.3 km corridor, and topic coverage. One repeat gives n=2 for this candidate and remains descriptive. If it reproduces both pace gain and screen pass, nominate `.15` for a larger paired comparison against frozen E034, M5 E033/E035, and frozen ALIM. If it fails, retain both outcomes and inspect trajectory state and intermediate profile stages before proposing a new update law.

## Results

Pending. E037 is retained as the development screen; this repeat does not authorize tuning.
