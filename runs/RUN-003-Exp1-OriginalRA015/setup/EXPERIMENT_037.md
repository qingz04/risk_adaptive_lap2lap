# E037 pre-registration — historical-gain RiskAdaptive matched screen

**Question.** Under the same no-warm-up matched platform as E033/E034/E035/E036, does restoring the historical E015/E016 gain of 0.15 to the low-risk branch reduce the large local profile increments and tracking excursion seen in E036 (.40)?

**Hypothesis.** E036 produced +6 to +8 m/s raw requests in several adjacent bins and memory near 30.9 m/s, followed by lateral P95≈2.94 m at s=2280–2294 m and a monitor stop at s=2294.06 m. Setting both RiskAdaptive gains to .15 should produce smaller spatial reference growth at s≈2.2–2.3 km. This is a targeted gain ablation, not an assumption that .15 is safe or optimal.

**Only change from E036:** `risk_adaptive_low_risk_log_gain: 0.40 → 0.15`. Nominal gain was already .15. Zero warm-up learning remains enabled to match the M5/fixed control protocol; this is therefore not a full E015/E016 procedure replication.

**Frozen conditions:** same Monza Low-Poly corrected centerline/hash, AV24/IAC, visible GUI, fresh hot-start setup, fixed Pure Pursuit + speed PID/feedforward, downshift 1800 rpm, 8 m bins, 15 m/s initial speed, curvature bootstrap 8 m/s², ISSE-002 cap, C2 projection, stability governor, and all external stops. Hard monitor: lateral 3 m; stability risk .50 above 5 m/s; telemetry timeout 12 s; planned endpoint 3 valid laps. P95 screen 1.20 m is an eligibility screen only, not a physical boundary or guarantee.

**Prediction:** 3 valid laps or unchanged monitor stop; the changed gain should reduce the local learned profile at segments 273–289 relative to E036. Pace improvement is secondary and not guaranteed. Analyze per-bin raw request, final memory, actual/reference speed, lateral error, actuator and dynamic channels before selecting the next mechanism. No tuning from one run.

**E036 result considered before registration:** one valid lap 169.630 s then lateral pause at s=2294.0586 m, |e_y|=3.0165 m. Raw data show actuator risk 0.618, tracking risk 0.359, stability risk 0, |beta|≈0.0069 rad, and actual speed about 0.95 m/s above local command. The monitor and threshold remain unchanged.
