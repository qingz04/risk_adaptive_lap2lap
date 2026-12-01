# speed_optimizer

The core algorithm. Owns `v_mem(s)` and is the only package allowed to modify it.

Learning is deliberately model-free: no tire friction identification, no bicycle model, no
physical acceleration envelope. It learns the maximum practically usable speed of the
closed-loop system at each track location from repeated execution evidence.

## Update law

The raw exploration step expresses only the direction of the feasible boundary:

```
ṽ(i) = v_mem(i) + η · [1 − r_max(i)]      r < 1 push up, r > 1 pull down
v_min ≤ v_mem(i) ≤ v_max
η_down > η_up                              explore slowly, back off quickly
```

Nothing is written until the attribution gate approves it. That gate is the contribution:

| State | Action |
|---|---|
| `VALID` | `v_mem ← v_mem + η_up · [1 − r_max]` |
| `SATURATED` | `v_mem ← v_mem` (no further exploration; optional soft cap toward achieved speed) |
| `UNSAFE` | `v_mem ← v_mem − η_down · [r_max − 1]`, applied over the pre-event buffer too |
| `TRANSIENT` | `v_mem ← v_mem` (frozen) |
| `WARMUP` | `v_mem ← v_mem` (ignored) |

After the gated update, smooth the profile so it stays executable:

```
min_v  ‖v − ṽ‖² + λ‖D²v‖²
optional kinematic preview:  v_{i+1}² − v_i² ≤ 2 · a_max · Δs
```

The kinematic relation exists only to make the reference followable. It is not a vehicle
model and is not claimed as a contribution.

## Baselines

All methods share the same node, risk signals, track segmentation, raw update law,
smoothing and acceleration projection. `update_rule` selects the raw numerical law;
`memory_policy` independently selects how attribution controls persistent writes. This
allows a paired baseline to differ only in its memory-write policy.

| `memory_policy` | Mechanism | Purpose |
|---|---|---|
| `fixed` | Keep the initial profile | No-learning performance floor |
| `naive` | Apply the raw update to every observed segment regardless of attribution | Tests whether ignoring cause contaminates memory |
| `decay` | Apply the raw update and a uniform forgetting factor to all non-warm-up segments | Tests generic forgetting |
| `selective` | Apply cause-aware write / freeze / overwrite gates | Proposed method |

Warm-up remains frozen in every method. `auto` maps legacy `fixed`, `naive`, and
`decay` update-rule names to the same-named write policies; other update rules map to
`selective`. Confirmatory runs must name `memory_policy` explicitly.

| `update_rule` | Mechanism | Purpose |
|---|---|---|
| `fixed` / `naive` / `decay` / `selective` | Shared scalar risk update | Basic learning-rate comparison |
| `history` | Three-lap quality-weighted execution evidence; rising-risk trend damps upward updates; confirmed loss of control produces a separate downward update | History-Aware candidate (M4, unvalidated) |
| `tracking_adaptive` | Tracking-aware raw update; `eta_up` tapers with prior valid-lap P95 lateral error | Tracking-sensitive candidate |
| `tracking_local_guard` | Spatial tracking taper and local downshift | Current LVMS simulator setting |
| `risk_adaptive` | Multiplicative risk-ratio update with no additive speed-step ceiling | Risk-sensitive candidate; validate post-projection gate before promotion |

For selective risk-adaptive writes, the post-smoothing and post-projection
profile is clamped locally: a segment at or above `risk_adaptive_target`, or
without enough evidence, cannot gain memory from neighboring segments. The
current candidate combines the P95 risk report and local P95 absolute lateral
error as `r_eff=max(risk_P95, risk_target * lateral_P95 /
risk_adaptive_lateral_target_m)`. The multiplicative rule uses `r_eff`, while
the raw risk P95 and lateral P95 remain separately logged. This preserves fast
growth on low-risk, well-tracked segments without a fixed additive step limit.
Audit saved snapshots with `tools/audit_risk_adaptive_gate.py` in addition to
the general attribution invariant audit.

For `tracking_adaptive`, only TrackPosition samples from segments attributed VALID are
used to compute a lap P95. The next lap's upward step keeps full `eta_up` at or below
`tracking_p95_target_m`, then decreases linearly to `tracking_min_eta_scale * eta_up`
by `tracking_p95_limit_m`. The risk update, down-step, attribution gate, smoothing and
acceleration projection are unchanged. This lap-level feedback schedule is not a safety
guarantee. The measured P95 and selected scale are logged in every `v_mem` snapshot row
and in the optimizer log.

`history` is an experimental candidate, not a safety guarantee. It keeps the most recent
`history_length` records per segment, gives non-VALID or missing observations zero evidence
quality, and computes `rho` as quality support divided by the configured history length.
Execution quality is based on RMS speed-tracking error, feasibility risk and actuator
proximity to its limit. The upward update is damped by positive risk trend; a loss-of-control
label receives an independent downward correction so averaging cannot cancel it. The same
smoothing, acceleration projection, limits and attribution gate are applied as for the other
methods. Per-segment `v_mem` snapshots include `history_n`, `history_rho`, `history_q`,
`history_rbar` and `history_delta_risk` for auditability.

Sweep the `decay` forgetting factor across several values rather than picking one. Each
value is a point on a contamination-versus-adaptation trade-off curve; showing `selective`
sitting below that curve is the strongest single argument the paper can make, and it
answers "why not just tune the forgetting factor" before it is asked.

## Subscribes

| Topic | Type | Why |
|---|---|---|
| `/l2l/attribution` | `l2l_msgs/Attribution` | The write gate |
| `/l2l/risk` | `l2l_msgs/RiskReport` | `r_max` drives update magnitude |
| `/l2l/track_position` | `l2l_msgs/TrackPosition` | Segment index, lap boundary |
| `/l2l/run_state` | `l2l_msgs/RunState` | Reset / freeze memory between runs |

## Publishes

| Topic | Type | Rate | Consumers |
|---|---|---|---|
| `/l2l/speed_profile_update` | `l2l_msgs/SpeedProfile` | per lap | `racing_reference` |
| `/l2l/memory_update` | `l2l_msgs/MemoryUpdate` | per lap | logging, analysis |

```
MemoryUpdate
  std_msgs/Header header
  uint16    lap
  float32[] v_mem_before
  float32[] v_mem_after
  uint8[]   state_per_segment   # attribution that produced each write
  uint8[]   write_source        # VALID / UNSAFE / SATURATED / frozen
```

Logging before, after and the deciding state for every segment is what makes the memory
plots reconstructable offline without re-running anything.

## Parameters

| Name | Default | Note |
|---|---|---|
| `update_rule` | `selective` | `fixed` / `naive` / `decay` / `selective` / `history` / `tracking_adaptive` / `tracking_local_guard` |
| `eta_up` | 0.3 | Upward exploration rate [m/s per lap] |
| `eta_down` | 1.5 | Downward rate; must exceed `eta_up` |
| `history_length` | 3 | History-Aware only; per-segment lap records |
| `history_risk_trend_lambda` | 2.0 | History-Aware only; damping for worsening risk |
| `history_speed_error_scale_mps` | 1.0 | History-Aware only; execution-quality scale |
| `history_loc_drop_mps` | 1.5 | History-Aware only; extra correction after loss of control |
| `history_max_step_up_mps` | 1.5 | History-Aware only; upward step cap per lap |
| `history_max_step_down_mps` | 5.0 | History-Aware only; downward step cap per lap |
| `tracking_p95_target_m` | 0.19 | Tracking-adaptive only; full step below this valid-lap P95 lateral error |
| `tracking_p95_limit_m` | 0.26 | Tracking-adaptive only; reach minimum eta scale by this P95 lateral error |
| `tracking_min_eta_scale` | 0.40 | Tracking-adaptive only; floor on the configured `eta_up` |
| `tracking_local_downshift_limit_m` | 0.35 | Local guard only; P95 threshold for a tracking-driven local decrease |
| `tracking_local_downshift_mps` | 0.50 | Local guard only; maximum per-lap decrease for a high-error segment |
| `tracking_local_min_samples` | 8 | Local guard only; minimum prior-lap valid samples per segment |
| `decay_factor` | 0.95 | `decay` rule only; sweep this |
| `lambda_smooth` | 1.0 | Profile regularization weight |
| `a_max_mps2` | 8.0 | Kinematic preview limit |
| `apply_at_lap_end` | true | Update once per lap, not continuously |

## Notes

**Update once per lap, at the lap boundary.** Mid-lap updates make `v_cmd` change while the
car is inside the segment it is learning about, which confounds the evidence and makes
results depend on where the lap started.

**Lap 0 never writes.** The standing start is not representative, and its startup region
must not enter persistent memory.

**Persist `v_mem` to disk at every lap boundary.** Runs are long and a crash on lap 18
should not cost the whole run. It also lets the analysis step reconstruct memory evolution
without replaying bags.

`tracking_adaptive` and `tracking_local_guard` are development candidates. The global
taper can reduce learning across the whole course while a few local segments dominate the
tracking-error tail. The local guard uses prior-lap per-segment P95, freezes upward learning
at the configured limit, and can decrease only a high-error segment. Both rules need
fresh GUI evidence and the matched-lap gates in the experiment plan before they can be
used as a selected method.

**The asymmetry is the safety argument.** `η_down > η_up` means the learner approaches the
limit cautiously and retreats fast. Keep the ratio fixed across all final experiments —
retuning per scenario would invalidate the comparison.
