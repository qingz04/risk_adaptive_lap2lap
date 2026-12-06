# Selected results

Six figures from the archived runs of this study. Every number behind them
comes from the per-lap records of runs that actually finished the lap being
plotted; no lap is interpolated across a safety stop. The per-run archive is
not distributed in this repository; each run is named in the figures and in the
`_runs` key of the matching [`../configs/`](../configs) file.

Sample sizes are small — one or two runs per setting — so the figures show what
happened in these runs, not a significance claim.

---

## Simulation environment

![PAIRSim at the green flag](figures/pairsim_monza_green_flag.png)

All runs use PAIRSim with the AV-24 vehicle on the Monza low-poly circuit
(5788.3 m, divided into 724 segments of 7.995 m). The screenshot is the green
flag of run E070, with the track flag, lap timer and vehicle telemetry the
operator sees; Full Course Yellow is set from this GUI by hand, never by the
stack. The simulator is not part of this repository and must be licensed
separately.

---

## Lap time across ten laps

![Lap time evolution](figures/lap_time_evolution.png)

All arms start from the same initial velocity profile, so lap 1 is 169.5–170.0 s
everywhere; the risk-adaptive arm reaches about 161 s after a single update,
while ALIM at λ = 1.0 needs eight laps to pass 163 s. Both methods then drift
upward rather than settling: the RA run gives back about 1.6 s from its lap-3
best, and ALIM degrades more the higher λ is, with λ = 3.0 terminated during
lap 10. **Neither method is converged at lap 10**, and by lap 10 the RA run is
not faster than ALIM at λ = 1.0 (162.6 s vs 162.5 s).

---

## ALIM gain sweep, cumulative time

![ALIM gain sweep](figures/alim_gain_sweep_cumulative.png)

Cumulative lap time at the 3-, 5- and 10-lap horizons for λ ∈ {1.0, 1.5, 2.0, 3.0}
against Original RA; hatched bars are safety-terminated runs and `N/A` marks a
horizon a run never reached. RA is ahead at every horizon it completes (1627.5 s
vs 1648.9 s over ten laps), but the two RA runs in the archive differ by 9.7 s
over the same horizon, so with n = 2 this ordering is not resolved by the data.
Two further caveats: the λ = 1.0 arm shown here starts learning one lap later
than λ = 1.5–3.0, so this is not a clean sweep across all four gains, and the
aligned λ = 1.0 comparator was itself censored at 5 of 10 laps.

---

## Spatial velocity memory after the first update

![Velocity profile after the first update](figures/velocity_profile_after_first_update.png)

Stored velocity across the full lap after one update, for the four risk-channel
variants, against the shared initial profile in grey. One lap of evidence raises
the profile over most of the track while keeping the corner minima, and the four
variants very nearly coincide at this point — the channel set barely changes the
first update in aggregate. This is a single update; it says nothing about where
the profiles end up, and the arms diverge sharply afterwards.

---

## Where the channel set matters: segment 78

![Segment 78 memory by channel set](figures/segment78_memory_by_channel_set.png)

Segment 78 is a slow corner (initial memory 10.76 m/s) and is where the
aggregate picture above breaks down. Learning from tracking alone raises it to
14.18 m/s in one update and tracking+stability to 13.07 m/s, while adding the
actuator channel holds it and then lowers it slowly over ten laps. The two
curves that rise stop at lap 1 because both runs were terminated in lap 2 — at
this same segment.

---

## Completed laps and how each run ended

![Completed laps by arm](figures/completed_laps_by_arm.png)

Completed valid scored laps per run, each annotated with its termination event,
distance, segment and the value that triggered it. RA-T and RA-TS reached 1 of
10 laps, the runtime-anomalous RA-TSA repeat 4 of 10, and one Original RA run
stopped at 2 of 10 on stability risk, while RA-TSA, RA-SF and the other Original
RA run completed all ten. These are the runs plotted in the figures above and
not the whole archive — the archive holds 23 runs with further censored and
failed ones, so this chart is not a completion rate for either method.

---

## What these figures do not show

- No significance test is implied anywhere; n is 1–2 runs per setting.
- Lateral error is higher in the RA arms through the run (P95 around 1.0–1.1 m
  at lap 10, against roughly 0.82 m for ALIM at λ = 1.0). Speed and tracking
  accuracy move in opposite directions here and the figures above show only speed.
- Boundary risk is identically zero in every run because the simulator exposes
  no track-edge margin, so nothing here measures distance to the track limit.
- [`ALGORITHM.md`](ALGORITHM.md) lists the implemented behaviours that are
  preserved deliberately rather than fixed, several of which bear on how these
  curves should be read.
