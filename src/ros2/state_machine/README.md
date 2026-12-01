# state_machine

Experience attribution. Decides *why* a segment executed the way it did, and therefore
what the memory is allowed to do about it.

This is the research layer. The same slow or messy execution can demand opposite memory
actions depending on its cause, so this package answers one question per segment: should
this evidence be ignored, frozen, capped, punished, or rewarded?

```
observed anomaly / risk  ->  cause attribution  ->  gated memory write
```

## States

| State | Evidence | What `speed_optimizer` does |
|---|---|---|
| `WARMUP` | Standing start, reset transient, stale sensors | Ignore entirely |
| `TRANSIENT` | An external constraint was binding: ghost ahead, yellow flag, safety cap | Freeze `v_mem` locally; only `v_cmd` drops |
| `SATURATED` | Throttle near max and speed error persists, but stability is fine | Stop exploring upward; optionally soft-cap toward achievable speed |
| `UNSAFE` | Large lateral error, edge violation, large or diverging `β`, severe actuator saturation | Aggressive downward update, including a pre-event buffer |
| `VALID` | Clean execution, no external constraint, manageable risk | Slow upward exploration |

Priority when several apply: `WARMUP` > `TRANSIENT` > `UNSAFE` > `SATURATED` > `VALID`.
A spike in instability caused by braking for a ghost is not evidence that the segment is
slow, so it must not reduce `v_mem` — but it is still counted in the safety metrics.

## The two distinctions that matter

**SATURATED vs UNSAFE.** `SATURATED` means the reference is not reachable longitudinally —
the car asks for 60 m/s and can only do 42. `UNSAFE` means the reference is dynamically too
aggressive — the speed is reached but `β`, lateral error or edge risk is climbing. The
first stops exploration; the second drives memory down hard. Confusing them produces
either a learner that keeps raising an impossible target or one that never approaches
the limit.

**TRANSIENT is decided by an internal signal, not an oracle label.** A segment is
TRANSIENT when `v_env < v_mem` at that point, i.e. the binding constraint came from the
environment rather than from memory. The system knows this without being told. Stated as a
principle:

> Execution evidence may only be used to judge `v_mem` if the segment — and the approach
> into it — was actually driven by `v_mem`.

This matters for the paper. Attribution that depends on ground-truth labels is the main
reviewer-facing weakness; attribution derived from the system's own signals is defensible
and degrades gracefully under noisy perception.

## Subscribes

| Topic | Type | Why |
|---|---|---|
| `/l2l/risk` | `l2l_msgs/RiskReport` | All risk channels, `β`, speed error, throttle |
| `/l2l/track_position` | `l2l_msgs/TrackPosition` | Segment index, `lap_valid` |
| `/l2l/env_constraint` | `l2l_msgs/EnvConstraint` | Whether an external cap was binding |
| `/l2l/speed_profile` | `l2l_msgs/SpeedProfile` | `v_mem` at this segment, to test binding |
| `/vehicle_data` | `autonoma_msgs/VehicleData` | `sys_state`; not DRIVING implies `WARMUP` |

It deliberately does **not** subscribe to raw sensors. Risk computation lives in
`racing_measurement` so every baseline is scored identically.

## Publishes

| Topic | Type | Rate | Consumers |
|---|---|---|---|
| `/l2l/attribution` | `l2l_msgs/Attribution` | 100 Hz | `speed_optimizer`, logging |

```
Attribution
  std_msgs/Header header
  uint8 WARMUP=0
  uint8 TRANSIENT=1
  uint8 SATURATED=2
  uint8 UNSAFE=3
  uint8 VALID=4
  uint8   state
  uint16  segment
  float32 s
  string  reason          # human-readable, for debugging and the confusion matrix
```

## Parameters

| Name | Default | Note |
|---|---|---|
| `speed_error_threshold_mps` | 3.0 | `e_v` above this may indicate saturation |
| `saturation_hold_s` | 1.0 | How long it must persist before `SATURATED` |
| `throttle_saturation_frac` | 0.95 | Throttle considered maxed above this |
| `unsafe_risk_threshold` | 1.0 | `r_max` above this is `UNSAFE` |
| `pre_event_buffer_m` | 50.0 | Segments before an `UNSAFE` event also marked |
| `recovery_hold_s` | 0.5 | Speed must hold near `v_mem` to exit recovery |
| `recovery_max_m` | 500.0 | Hard cap so recovery cannot run forever |

## Notes

**`UNSAFE` must mark a pre-event buffer.** Risk signals lag their cause — a car that goes
unstable mid-corner usually entered too fast. Punishing only the segment where the risk
peaked will never fix the entry.

**`TRANSIENT` must extend past the end of the constraint.** When a ghost disappears or a
flag clears, the car is still well below `v_mem` and accelerating at full throttle. That
is precisely the `SATURATED` signature, so without a recovery window the segments
downstream of every disturbance get mislabeled. Hold `TRANSIENT` until speed has returned
to within `delta` of `v_mem` for `recovery_hold_s`, bounded by `recovery_max_m`.

**Use hysteresis on entry and exit.** With sensor noise, a bare threshold on binding will
chatter and fragment segment labels.

**Log `reason` for every transition.** The attribution confusion matrix — predicted label
versus ground-truth cause known to the simulator — is a cheap and persuasive paper result,
but only if the reasons were recorded.
