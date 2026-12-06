"""ALIM baseline: fuzzy acceleration-limit ILC and its speed planner.

Adapted from Alp et al., "Outracing a National Level Model Racing Car
Champion" (J. Field Robotics, 2026), Eqs. 32-35. The article gives the
breakpoints and saturation values but not numerical ``a1``/``a2``; the defaults
below make the middle branch continuous at both published breakpoints and are
an explicitly documented reconstruction, not the original implementation.

Two properties of the reconstruction matter when reading results:

* Of the three fuzzy terms only the RMS-error term can be negative. The peak
  error and steering terms are bounded below by zero, so steering demand can
  reward a segment but never penalise it.
* ``velocity_profile_from_alim`` is this baseline's own planner: a curvature
  bound plus forward/backward combined-acceleration integration. It is not the
  shared :mod:`projection` pipeline used by the risk-adaptive learner.
"""

import math


def fuzzy_acceleration_increment(
    rms_lateral_m, max_abs_lateral_m, max_steering_deg, *, a1=4.5, a2=4.0 / 15.0,
):
    """Summed local acceleration-limit increment [m/s^2].

    ``max_steering_deg`` is a front road-wheel angle, not a steering-wheel
    command; the node converts through the follower's steering ratio.
    """
    rms_e = max(0.0, float(rms_lateral_m))
    max_e = abs(float(max_abs_lateral_m))
    delta = abs(float(max_steering_deg))

    if rms_e <= 0.2:
        inc_e = 0.3
    elif rms_e < 0.4:
        # The article keeps the middle branch saturated at the same extremes as
        # the outer branches. Clipping is a no-op for the endpoint-continuous
        # reconstruction but matters when a2 is retuned for another platform.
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
        # Interpolates the article's +0.3 at 5 deg and 0 at 15 deg.
        inc_steer = 0.03 * (15.0 - delta)
    else:
        inc_steer = 0.0

    return inc_e + inc_peak + inc_steer


def update_acceleration_limits(
    a_lim, rms_lateral, max_abs_lateral, max_steering_deg, *,
    a1=4.5, a2=4.0 / 15.0, min_accel=1.0, max_accel=17.0, learning_gain=1.0,
):
    """One spatially local fuzzy update, scaled by the gain, then saturated.

    ``learning_gain = 1`` reproduces the historical update exactly. The gain
    scales the summed increment, not its three component rules, and applies to
    increases and decreases alike.
    """
    out = []
    for previous, rms_e, max_e, steer in zip(
        a_lim, rms_lateral, max_abs_lateral, max_steering_deg
    ):
        delta = fuzzy_acceleration_increment(rms_e, max_e, steer, a1=a1, a2=a2)
        out.append(
            min(max(float(previous) + float(learning_gain) * delta, min_accel), max_accel)
        )
    return out


def velocity_profile_from_alim(
    a_lim, curvature, ds, *, v_max=75.0, passes=8, speed_ceiling=None,
):
    """Cyclic speed profile from lateral and combined-acceleration limits.

    Curvature speed bound, then forward and backward space integration on the
    friction ellipse. Repeated cyclic passes enforce feasibility across the lap
    seam as well as within the open sequence.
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
        for i in range(n):  # acceleration pass, including the wrap to 0
            j = (i + 1) % n
            ay = speed[i] * speed[i] * abs(float(curvature[i]))
            ax = math.sqrt(max(0.0, float(a_lim[i]) ** 2 - ay * ay))
            reachable = math.sqrt(max(0.0, speed[i] ** 2 + 2.0 * ax * ds))
            candidate = min(speed[j], reachable)
            changed = max(changed, speed[j] - candidate)
            speed[j] = candidate
        for i in range(n - 1, -1, -1):  # braking pass, backwards across the seam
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
