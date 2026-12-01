"""Fuzzy acceleration-limit ILC and its forward/backward speed planner.

The update blocks follow Alp et al., ``Outracing a National Level Model Racing
Car Champion`` (J. Field Robotics, 2026), Eqs. 32--35. The main article gives
the breakpoints and saturation values but not numerical ``a1``/``a2`` values;
the defaults below make the middle branch continuous at both published
breakpoints and are therefore an explicitly documented reconstruction.
"""

import math


def fuzzy_acceleration_increment(
    rms_lateral_m,
    max_abs_lateral_m,
    max_steering_deg,
    *,
    a1=4.5,
    a2=4.0 / 15.0,
):
    """Return the paper's summed local acceleration-limit increment [m/s²]."""
    rms_e = max(0.0, float(rms_lateral_m))
    max_e = abs(float(max_abs_lateral_m))
    delta = abs(float(max_steering_deg))

    if rms_e <= 0.2:
        inc_e = 0.3
    elif rms_e < 0.4:
        # The paper states the middle branch remains saturated at the same
        # maximum increment/decrement as the outer branches. Clipping is a
        # no-op for the endpoint-continuous reconstruction (a1=4.5,
        # a2=4/15), but matters when tuning a2 for another platform.
        inc_e = min(0.3, max(-0.6, a1 * (a2 - rms_e)))
    else:
        inc_e = -0.6

    if max_e <= 0.1:
        inc_peak = 0.3
    elif max_e < 0.2:
        inc_peak = 3.0 * (0.2 - max_e)
    else:
        inc_peak = 0.0

    if delta <= 5.0:
        inc_steer = 0.3
    elif delta < 15.0:
        # Linear interpolation of the paper's stated +0.3 at 5 deg and 0 at
        # 15 deg; the HTML equation has an OCR/unit inconsistency in this term.
        inc_steer = 0.03 * (15.0 - delta)
    else:
        inc_steer = 0.0

    return inc_e + inc_peak + inc_steer


def update_acceleration_limits(
    a_lim,
    rms_lateral,
    max_abs_lateral,
    max_steering_deg,
    *,
    a1=4.5,
    a2=4.0 / 15.0,
    min_accel=1.0,
    max_accel=17.0,
):
    """Apply one spatially local fuzzy update and saturate the result."""
    out = []
    for previous, rms_e, max_e, steer in zip(
        a_lim, rms_lateral, max_abs_lateral, max_steering_deg
    ):
        delta = fuzzy_acceleration_increment(
            rms_e, max_e, steer, a1=a1, a2=a2
        )
        out.append(min(max(float(previous) + delta, min_accel), max_accel))
    return out


def velocity_profile_from_alim(
    a_lim, curvature, ds, v_max=75.0, passes=8, speed_ceiling=None
):
    """Generate a cyclic speed profile from lateral and combined-accel limits.

    Implements the paper's curvature speed bound followed by forward and
    backward space integration. Repeated cyclic passes enforce feasibility
    across the lap seam as well as within the open sequence.
    """
    if len(a_lim) != len(curvature):
        raise ValueError("a_lim and curvature must have the same length")
    n = len(a_lim)
    if n == 0 or ds <= 0.0:
        raise ValueError("profile must be non-empty and ds positive")
    if speed_ceiling is not None and len(speed_ceiling) != n:
        raise ValueError("speed_ceiling must match the track segment count")

    ceilings = (
        [float(v_max)] * n
        if speed_ceiling is None
        else [min(float(v_max), max(0.0, float(v))) for v in speed_ceiling]
    )

    speed = []
    for accel, kappa in zip(a_lim, curvature):
        a = max(0.05, float(accel))
        k = abs(float(kappa))
        speed.append(min(
            ceilings[len(speed)],
            math.sqrt(a / k) if k > 1e-8 else float(v_max),
        ))

    for _ in range(max(1, int(passes))):
        changed = 0.0
        # Acceleration pass, including the wrap from the final segment to 0.
        for i in range(n):
            j = (i + 1) % n
            ay = speed[i] * speed[i] * abs(float(curvature[i]))
            ax = math.sqrt(max(0.0, float(a_lim[i]) ** 2 - ay * ay))
            reachable = math.sqrt(max(0.0, speed[i] ** 2 + 2.0 * ax * ds))
            candidate = min(speed[j], reachable)
            changed = max(changed, speed[j] - candidate)
            speed[j] = candidate

        # Braking pass, walking backwards across the seam.
        for i in range(n - 1, -1, -1):
            j = (i - 1) % n
            ay = speed[i] * speed[i] * abs(float(curvature[i]))
            ax = math.sqrt(max(0.0, float(a_lim[i]) ** 2 - ay * ay))
            reachable = math.sqrt(max(0.0, speed[i] ** 2 + 2.0 * ax * ds))
            candidate = min(speed[j], reachable)
            changed = max(changed, speed[j] - candidate)
            speed[j] = candidate
        if changed < 1e-5:
            break
    return speed
