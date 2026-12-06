"""Learning gates: which requested writes are allowed to reach speed memory.

Three stages, in the order the node applies them:

1. :func:`frozen_mask`            -- WARMUP / TRANSIENT segments are boundary
                                     conditions for the projection operators.
2. :func:`apply_write_gate`       -- per-segment attribution decides whether a
                                     raw step lands, plus the pre-event taper.
3. :func:`clamp_after_projection` -- smoothing and the acceleration projection
                                     couple neighbours and can otherwise undo
                                     stage 2, so the decision is re-imposed.

State codes mirror ``l2l_msgs/Attribution``; they are duplicated here so this
module stays importable without a ROS environment.
"""

WARMUP = 0
TRANSIENT = 1
SATURATED = 2
UNSAFE = 3
VALID = 4

NAMES = {
    WARMUP: "WARMUP",
    TRANSIENT: "TRANSIENT",
    SATURATED: "SATURATED",
    UNSAFE: "UNSAFE",
    VALID: "VALID",
}

# Attribution priority when several labels are seen in one segment in one lap.
PRIORITY = [WARMUP, TRANSIENT, UNSAFE, SATURATED, VALID]


def merge_state(current, incoming):
    """Keep the highest-priority label seen in a segment during the lap."""
    if current is None:
        return incoming
    return incoming if PRIORITY.index(incoming) < PRIORITY.index(current) else current


def frozen_mask(states):
    """Segments whose stored value no operator may write this lap."""
    return [state in (WARMUP, TRANSIENT) for state in states]


def apply_write_gate(
    before, raw, states, *,
    max_speed_seen, segment_length, pre_buffer_m, soft_cap=True,
):
    """Attribution decides whether each raw step is allowed to land.

    VALID     take the step.
    UNSAFE    never upward; a classifier can call a segment unsafe before the
              update law's own neutral point, so take the smaller of the two.
    SATURATED stop exploring upward; with ``soft_cap`` pull memory toward the
              speed the car actually reached, so the reference stops drifting
              above an unreachable value.
    other     frozen.

    Risk signals lag their cause: a car that goes unstable mid-corner usually
    entered too fast. Any reduction on an UNSAFE segment is therefore tapered
    backwards over ``pre_buffer_m`` so the entry is corrected too.
    """
    gated = list(before)
    unsafe = set()
    n = len(before)

    for i, state in enumerate(states):
        if state == VALID:
            gated[i] = raw[i]
        elif state == UNSAFE:
            gated[i] = min(before[i], raw[i])
            unsafe.add(i)
        elif state == SATURATED:
            if soft_cap and i in max_speed_seen:
                gated[i] = min(before[i], max(0.0, max_speed_seen[i]))
            else:
                gated[i] = before[i]
        else:
            gated[i] = before[i]

    span = max(1, int(round(pre_buffer_m / segment_length)))
    for i in unsafe:
        drop = before[i] - gated[i]
        if drop <= 0.0:
            continue
        for k in range(1, span + 1):
            j = (i - k) % n
            if states[j] in (TRANSIENT, WARMUP):
                continue
            taper = drop * (1.0 - k / (span + 1.0))
            gated[j] = min(gated[j], before[j] - taper)
    return gated


def clamp_after_projection(
    before, projected, states, frozen, *, v_min, v_max, may_rise,
):
    """Re-impose the gate decision after the projection operators.

    ``may_rise`` is the set of segments whose own update actually requested an
    increase. Everything else is held at or below its previous value, so a
    low-risk neighbour cannot push an unsafe, saturated, trend-gated or
    under-sampled segment upward through smoothing.
    """
    out = []
    for i, value in enumerate(projected):
        if frozen[i]:
            out.append(before[i])
            continue
        value = min(max(value, v_min), v_max)
        if states[i] in (UNSAFE, SATURATED) or i not in may_rise:
            value = min(value, before[i])
        out.append(value)
    return out
