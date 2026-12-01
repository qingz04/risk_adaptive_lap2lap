# E040 — RiskAdaptive with safety/feasibility separation

## Purpose

Screen a narrowly targeted correction to the attribution failure observed in
E037/E038. Those runs show 58–84 of 724 segment bins per scored lap labeled
`UNSAFE` with `r_feasibility >= 1`, while all recorded physical-safety channels
(`r_tracking`, `r_boundary`, `r_stability`, `r_actuator`) remained below the
state machine's unsafe-entry threshold of 1.0. None of those bins reached the
existing `SATURATED` state because classification checks composite `r_max`
first. The external safety monitor thresholds are not changed.

## Candidate mechanism

Define physical-safety risk

\[
R_s(i,t)=\max\{r_{tracking},r_{boundary},r_{stability},r_{actuator}\},
\]

and retain execution-feasibility risk

\[
R_f(i,t)=r_{feasibility}
=\min\!\left(1.5,\frac{v_{cmd}-v_{actual}}{e_{max}}\right)
\]

only when throttle is saturated and the speed error is positive. Unsafe-entry
and unsafe-clear hysteresis still use the already configured thresholds
\(1.0\) and \(0.8\), respectively, but are evaluated on \(R_s\). Sustained
full-throttle shortfall is evaluated by the unchanged SATURATED timer and
stability condition. Its existing achieved-speed soft cap remains enabled.
RiskAdaptive's safety-conditioned learning statistic uses the P95 of \(R_s\);
\(R_f\) and the previous composite risk remain separately logged. No gain,
controller, planner, physical limit, or safety-monitor parameter changes.

## Prediction

The candidate should reclassify sustained straight-line command shortfall from
UNSAFE to SATURATED, reducing unreachable memory demand and the measured
velocity-tracking error. The expected lap-time change is neutral to modestly
positive; a slowdown greater than 1% over the 3 scored laps, any safety stop,
or a lateral P95 increase beyond the unchanged 1.20 m screening criterion
rejects the candidate. This run is screening evidence only; promotion requires
an independent repeat and then formal validation.

## Conditions

- Monza Low-Poly, AV24, Default, IAC, GUI verified before Drive.
- 724 bins, `segment_length=8.0 m` (resolved geometry 7.994861 m), shared initial
  curvature profile with 8 m/s² nominal acceleration and 75 m/s cap.
- Selective memory, RiskAdaptive gain 0.15, target 0.50, epsilon 0.02, minimum
  8 samples, lateral target 0.75 m, no lap-0 writes.
- Existing smooth/projection, preview planner, controller, runtime governor,
  safety monitor and all stop thresholds unchanged.
- One zero-write warm-up lap followed by three scored laps.

See `setup/manifest_preregistration.yaml` and `setup/run.sh` for the complete
pre-registered conditions. Preserve incomplete or failed data without repair.
