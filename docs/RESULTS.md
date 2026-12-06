# Selected results

Nine figures from this study. Every number behind them
comes from the per-lap records of runs that actually finished the lap being
plotted; no lap is interpolated across a safety stop. The per-run archive is
not distributed in this repository; each run is named in the figures and in the
`_runs` key of the matching [`../configs/`](../configs) file. The three
figures that are track geometry rather than run data regenerate from this
repository alone.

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

## The corner that segment 78 is part of

![Segment 78 on the track](figures/segment78_track_plan.png)

Segment 78 covers s = 623.6–631.6 m of the recorded centre line, inside the
first corner complex of the lap. The centre line is all the geometry there is:
no track edge is recorded anywhere in the stack, so the 3 m and 6 m rings are
the safety-monitor stop threshold and the configured `offtrack_lateral`, not
kerbs.

![Curvature around segment 78](figures/segment78_curvature.png)

Segment 78's own curvature is κ = 0.0438 1/m, a 22.8 m radius. Its neighbours
are tighter still: segments 77 and 81, at R = 14.5 m and 14.3 m, are the two
tightest of the 724 segments on the lap, and segment 78 sits between them.

![Curvature limit against the stored profile](figures/segment78_speed_limits.png)

At 8 m/s² of lateral acceleration segment 78's own radius would allow
13.51 m/s, but the 10.76 m/s it starts from is segment 77's limit, carried in
by the friction-ellipse passes. So raising this one segment is not a free
3.4 m/s: at the 14.19 m/s that was stored, the reference line alone asks for
8.8 m/s², above the 8 m/s² the profile was built for, and 9.7 m/s² at the
14.85 m/s the car was doing when the monitor stopped it. These three figures
regenerate from this repository alone.

---

## Where the channel set matters: segment 78

![Segment 78 channel ablation](figures/segment78_channel_ablation.png)

Every run enters that segment with the same stored 10.76 m/s. Learning from
tracking alone raised it to 14.19 m/s in one update and tracking+stability to
13.06 m/s; both runs were then stopped in the next lap at this very segment,
3.04 m and 3.01 m off line. Every arm that also watches the actuator channel
labels the segment UNSAFE instead, so the learner makes no decision there at
all and the memory drifts down 0.33–0.41 m/s over ten laps.

Panel B is that one update at each stage. Smoothing and the gradient limit
nearly doubled the tracking-only request (+1.84 → +3.44 m/s), and on the UNSAFE
arms they still pushed +0.82 to +1.01 m/s into the segment before the
post-projection clamp took it back to zero — a change in stored velocity is not
by itself a learning decision. Those four columns were logged only in the
Experiment 2 runs.

Both panels are read straight from the per-lap `v_mem` CSVs of the runs named
in them; nothing is averaged or fitted.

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
