"""Runtime stability governor: a local speed cap before sideslip becomes a spin.

An execution-layer intervention, active in every published run and identical
across arms. It is not part of either learner, but it is not purely advisory
either: when it fires, the node writes the capped profile into the speed
memory, and the lap boundary clears only the temporary ceiling array, not the
memory. Keep that in mind when reading stored-velocity traces.

Note also that ``stability_severity`` takes the measured yaw rate in addition
to the sideslip risk channel, so the guard can fire on yaw alone.
"""

import math


def stability_severity(r_stability, yaw_rate, *, yaw_warn=0.6, yaw_full=1.5):
    """Combine the sideslip risk channel with a normalised yaw-rate warning."""
    beta_risk = min(1.0, max(0.0, float(r_stability)))
    yaw_risk = min(
        1.0,
        max(0.0, (abs(float(yaw_rate)) - yaw_warn) / max(1e-6, yaw_full - yaw_warn)),
    )
    return max(beta_risk, yaw_risk)


def local_speed_cap(speed_mps, severity, *, base_factor=0.92, max_reduction=0.20):
    """Bounded cap on the *measured* speed; stronger instability cuts deeper.

    At zero severity the cap is still ``base_factor`` of current speed, so a
    firing guard always removes at least ``1 - base_factor`` of it.
    """
    severity = min(1.0, max(0.0, float(severity)))
    factor = min(1.0, max(0.5, float(base_factor) - float(max_reduction) * severity))
    return max(0.0, float(speed_mps)) * factor


def impose_local_speed_cap(ceilings, segment, cap_mps, ds, *, horizon_m=48.0):
    """Tighten a cyclic ceiling array from ``segment`` through the horizon."""
    if not ceilings or ds <= 0.0:
        raise ValueError("ceilings must be non-empty and ds must be positive")
    out = list(ceilings)
    n = len(out)
    steps = max(0, int(math.ceil(float(horizon_m) / float(ds))))
    for offset in range(steps + 1):
        out[(int(segment) + offset) % n] = min(float(out[(int(segment) + offset) % n]), float(cap_mps))
    return out
