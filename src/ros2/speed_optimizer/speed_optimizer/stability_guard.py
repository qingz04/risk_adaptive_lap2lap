"""Small, monotone speed-profile guard driven by measured sideslip and yaw."""

import math


def stability_severity(r_stability, yaw_rate, yaw_warn=0.6, yaw_full=1.5):
    """Combine the measured beta risk with a normalized yaw-rate warning."""
    beta_risk = min(1.0, max(0.0, float(r_stability)))
    yaw_risk = min(
        1.0,
        max(0.0, (abs(float(yaw_rate)) - yaw_warn) / max(1e-6, yaw_full-yaw_warn)),
    )
    return max(beta_risk, yaw_risk)


def local_speed_cap(speed_mps, severity, base_factor=0.92, max_reduction=0.20):
    """Return a bounded speed cap; stronger instability reduces it further."""
    severity = min(1.0, max(0.0, float(severity)))
    factor = min(1.0, max(0.5, float(base_factor) - float(max_reduction)*severity))
    return max(0.0, float(speed_mps)) * factor


def impose_local_speed_cap(ceilings, segment, cap_mps, ds, horizon_m=48.0):
    """Tighten a cyclic set of ceilings from the current point through a horizon."""
    if not ceilings or ds <= 0.0:
        raise ValueError("ceilings must be non-empty and ds must be positive")
    out = list(ceilings)
    n = len(out)
    steps = max(0, int(math.ceil(float(horizon_m) / float(ds))))
    for offset in range(steps + 1):
        i = (int(segment) + offset) % n
        out[i] = min(float(out[i]), float(cap_mps))
    return out
