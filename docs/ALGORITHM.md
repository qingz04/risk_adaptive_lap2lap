# Algorithm specification

What the code does, including the parts the paper states loosely. Numbers are
the values used in every reported run.

## 1. Risk channels (`racing_measurement`)

Published at control rate, independent of which learner is running.

| channel | definition | reaches 1.0 at |
|---|---|---|
| `r_tracking` | `min(1.5, (abs(e_y) / e_max) ** p)`, `e_max = 5 m`, `p = 2` | 5 m lateral error |
| `r_stability` | `clip((abs(beta) - 3 deg) / (12 - 3 deg), 0, 1.5)` | beta = 12 deg |
| `r_actuator` | `min(1.5, abs(delta_wheel) / 180 deg)` | 180 deg steering wheel (≈12 deg road wheel at ratio 15.015) |
| `r_feasibility` | `min(1.5, e_v+ / 5)` when throttle ≥ 0.95, else 0 | 5 m/s shortfall at full throttle |
| `r_boundary` | identically 0 — no track-edge signal exists in this configuration | never |

`r_max` is the max over all five. The learner instead takes the max over
`risk_channels_for_learning` only.

## 2. Attribution (`state_machine`)

One label per risk sample. Priority when several apply:
`WARMUP > TRANSIENT > UNSAFE(loss) > UNSAFE(risk) > SATURATED > VALID`.
A segment's label for the lap is the highest-priority label seen in it.

| state | condition | effect on memory |
|---|---|---|
| `WARMUP` | lap 0, invalid lap, or `sys_state != DRIVING` | frozen |
| `TRANSIENT` | an external constraint was binding, or within 500 m / 0.5 s hold of one clearing | frozen |
| `UNSAFE` | spin (`abs(beta) > 60 deg` or `abs(yaw) > 1.5 rad/s`), or incapacitated (speed < 0.4·command at full throttle for 2 s), or `learning_risk > 1.0` with 0.8 release hysteresis | never raised |
| `SATURATED` | throttle ≥ 0.95 and `e_v > 3 m/s` and stability risk < 0.8, held 1 s; only when `saturated_gate_enabled` | no upward exploration; `saturated_soft_cap` pulls memory to the achieved speed |
| `VALID` | none of the above | may explore upward |

A spin is labelled UNSAFE rather than given its own state, because a crash is
real evidence that the commanded speed was too high. The `loss_of_control` flag
rides alongside so `speed_optimizer` can settle the lap early — a crashed lap
never reaches the finish line.

## 3. Risk-adaptive learner (`risk_adaptive.py`)

Per qualifying segment, once per lap:

```
R_i      = P95 of the enabled-channel max over the segment's samples
R_lat,i  = r* · (e95_i / e_bar)                    r* = 0.50, e_bar = 0.75 m
R_eff,i  = max(R_i, R_lat,i)
alpha_i  = gain schedule below
v_i     <- v_i · ((r* + eps) / (R_eff,i + eps)) ** alpha_i      eps = 0.02
```

and, when the severe level reaches 1.0, the additive recovery
`v_i <- v_i - beta·(R_sev,i - 1)` with `beta = 2.5 m/s`. The severe level is
`max(peak_i, R_eff,i)`, or `R_eff,i` alone when
`risk_adaptive_severe_uses_peak: false`.

**Qualification.** A segment produces a decision only if it is `VALID`, has ≥ 8
risk samples, and has an observed local lateral P95 (≥ 8 lateral samples). The
whole lap is skipped if fewer than `max(100, 8·n_segments)` VALID lateral
samples were collected. Risk evidence alone never justifies an increase.

**Gain schedule.** `alpha = low_risk_gain` for `R_eff ≤ 0.20`, linear to
`nominal_gain` at `R_eff = r*`, then `nominal_gain` above. Every reported run
sets both to 0.15, so the schedule is inert and the gain is constant. The
default in this tree matches the runs; the two-level schedule remains reachable
by raising `risk_adaptive_low_risk_log_gain`.

**Trend gate.** Upward learning freezes for one lap (`alpha = 0`) when the
local lateral P95 rose by ≥ 0.02 m while `R_eff` was still below target.

## 4. Learning gates (`gates.py`)

1. `frozen_mask` — `WARMUP`/`TRANSIENT` segments are boundary conditions for
   every projection operator; their stored value is never written.
2. `apply_write_gate` — the table in §2, plus the **pre-event taper**: any
   reduction on an `UNSAFE` segment is tapered linearly backwards over
   `pre_event_buffer_m = 50 m` (≈6 segments), because a car that goes unstable
   mid-corner usually entered too fast.
3. `clamp_after_projection` — smoothing couples neighbours and can otherwise
   undo step 2, so any segment that did not itself request an increase is held
   at or below its previous value.

## 5. Velocity projection (`projection.py`)

RA: `smooth → limit_acceleration → bounds+clamps → incident ceiling →
project_downward`.
ALIM: `its own planner → incident ceiling → project_downward`. It does **not**
pass through `smooth` or `limit_acceleration`.

| operator | detail |
|---|---|
| `smooth` | Laplacian, `lambda = 0.2`, 3 sweeps, cyclic. Not one-sided: it can raise a slow segment toward faster neighbours. |
| `limit_acceleration` | `abs(v[j]² - v[i]²) ≤ 2·a_max·ds`, `a_max = 8 m/s²`, 2 passes (not iterated to convergence) |
| `project_downward` | same limit, one-sided, iterated to convergence, 1e-3 m/s² reserve for float32 |
| `apply_ceiling` | elementwise min against the incident-derived envelope |

## 6. ALIM baseline (`alim.py`)

Summed fuzzy increment from RMS lateral error, peak lateral error and peak road-wheel
angle, scaled by `alim_learning_gain`, added to a local acceleration limit in
`[1, 17] m/s²`, then a curvature bound plus forward/backward friction-ellipse
integration. Samples are shifted back by `alim_buffer_s = 0.35 s` using
measured speed; lateral inputs are scaled by `alim_error_scale = 0.5`.

Of the three fuzzy terms only the RMS-error term can be negative. The peak-error
and steering terms are bounded below by zero, so **steering demand can reward a
segment but never penalise it**. At the steering demand that makes RA gate
segment 78, ALIM's steering term is still positive.

## 7. Runtime stability governor (`stability_guard.py`)

Execution layer, identical in every arm, fires 0–8 times per run.
`severity = max(beta_risk, yaw_risk)` with yaw normalised over 0.6–1.5 rad/s,
so it can fire on yaw rate alone. Above `severity ≥ 0.18` and 15 m/s it caps
the next 48 m, starting 16 m ahead, at `speed · (0.92 - 0.20·severity)` — at
least an 8 % cut off the *measured* speed whenever it fires.

It writes the capped profile into the speed memory. The lap boundary clears the
ceiling array but not the memory, so stored-velocity traces contain governor
writes as well as learning writes.

## Known behaviours, preserved not fixed

These follow from the published configuration. They are kept so this tree
reproduces the reported numbers; each is a candidate change, not a bug fix to
apply silently.

1. **`e_bar` is the set point, not `r*`.** `R_lat` carries a factor `r*`, so it
   equals the target exactly at `e95 = e_bar = 0.75 m`, independently of `r*`.
   Since the channel P95 rarely binds, the loop equilibrates on lateral error.
   `r*` changes the gain curve and which channel binds, not the equilibrium.
2. **Two channels cannot gate.** The safety monitor stops a run at 3 m lateral
   error and at stability risk 0.50. So in any surviving lap `r_tracking ≤ 0.36`
   and `r_stability ≤ 0.50`, both below the UNSAFE threshold of 1.0. Only the
   actuator and feasibility channels can produce an UNSAFE label. That RA-T and
   RA-TS gate nothing follows from the scaling, not from the data.
3. **`UNSAFE` freezes rather than reduces.** An UNSAFE segment has no decision
   (§3 qualification), so `raw_step` returns 0 and the write gate holds the
   previous value; the pre-event taper also sees a zero drop and does nothing.
   Measured over the completed runs the mean change on UNSAFE segments is
   −0.02 to −0.09 m/s, and what little there is comes from smoothing. The
   `SATURATED` soft cap is two orders of magnitude stronger (−4.8 to −8.2 m/s).
4. **The severe branch is reachable only through `R_lat`.** A measured channel
   peak at or above 1.0 implies UNSAFE, hence no decision, hence no severe
   branch. Only `R_lat ≥ 1` — that is `e95 ≥ 1.5 m` — reaches it, which in the
   completed runs happens 47–92 times per run.
5. **The severe law is non-monotonic at the threshold.** Just below 1.0 the
   ratio law asks for about −1.0 m/s on a 10 m/s segment; at exactly 1.0 the
   additive law asks for 0, and only passes the ratio law again above ≈1.41.
   The write gate masks this in practice.
6. **A stored-velocity change is not a learning decision.** On E081 segment 78
   the learner requested +1.84 m/s (+17.1 %) and the stored value moved
   +3.44 m/s (+31.96 %); the rest is smoothing and the gradient limit pulling a
   slow corner toward faster neighbours. The four `update_*_mps` columns exist
   to separate the two.
7. **UNSAFE is a steering threshold in RA-TSA.** With only the actuator channel
   able to reach 1.0, `UNSAFE` there is equivalent to
   `abs(delta_wheel) ≥ 180 deg` with 0.8 release hysteresis.
