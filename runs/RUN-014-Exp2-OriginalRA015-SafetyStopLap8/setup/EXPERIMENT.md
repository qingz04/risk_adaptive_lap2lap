# E071-OriginalRiskAdaptive015-MatchedProfile-10Lap-IndependentRepeat2-Monza-20261129-001 pre-registration

- Treatment: exact historical E037/E038 RiskAdaptive learner restored from the captured E037 source snapshot. It uses the logged composite `r_max` (including feasibility) for the risk-ratio update and retains the E037/E038 attribution/learning semantics.
- Single planned factor against E065/E067: Original RiskAdaptive composite-risk law versus RA-SF-001 safety-only risk law. No safety monitor threshold changes.
- Shared protocol: Monza Low-Poly visible PAIRSim 8.3.4, Default / AV24-IAC, same corrected centerline and incident cap, initial 724-bin profile checksum `975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44`, 15 m/s initial speed, curvature bootstrap 8 m/s², zero-write warm-up, 8 m segments, same Pure Pursuit + speed PID/feedforward, 1800 rpm downshift, same C2 projection and runtime governor, same 3 m lateral / 0.50 stability / 12 s telemetry stops, 10 valid scored laps.
- Run validity requires GREEN-before-motion, fresh monotonic INS/GNSS, sim/ROS timing consistency, full 16/16 topic export, complete 10 valid laps (unless unchanged safety monitor censors), and per-lap timing/distance consistency. Never rescale data.
- Outcomes: lap times and cumulative at laps 3/5/10; best/mean; actual and commanded speed, velocity RMSE, lateral P95/max, warning exposure, off-track and safety stops.
- Decision: retain the run regardless of outcome. Analyze after run 1 before deciding whether to launch the exact independent repeat.
