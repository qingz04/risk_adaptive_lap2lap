"""Velocity projection: turn a requested speed memory into an executable one.

Shared by every learner. Pure functions, no ROS, no vehicle model. The order
used by the node is

    smooth -> limit_acceleration -> bounds -> incident ceiling -> project_downward

``frozen[i] = True`` marks a segment whose stored value must not be written by
any of these operators (WARMUP / TRANSIENT evidence); it acts as a boundary
condition rather than a value to be corrected.

Note that smoothing is *not* one-sided: it can raise a slow segment toward
faster neighbours. That is why the node applies the anti-leak clamps in
``gates.clamp_after_projection`` afterwards.
"""

import math


def smooth(v, *, lam, iterations, frozen=None):
    """Laplacian smoothing on the closed loop.

    Stand-in for a ||D^2 v||^2 regulariser: a point-to-point jump in the
    reference is not executable. Frozen entries stay unchanged.
    """
    out = list(v)
    n = len(out)
    frozen = frozen or [False] * n
    for _ in range(iterations):
        smoothed = list(out)
        for i in range(n):
            if frozen[i]:
                continue
            smoothed[i] = out[i] + lam * (
                out[(i - 1) % n] - 2.0 * out[i] + out[(i + 1) % n]
            )
        out = smoothed
    return out


def limit_acceleration(v, *, a_max, ds, frozen=None, passes=2):
    """Enforce |v[j]^2 - v[i]^2| <= 2*a_max*ds, raising or lowering as needed.

    Two passes so the limit propagates across the lap seam. When one endpoint
    is frozen the free endpoint is moved instead; frozen memory is never
    written. This is a kinematic followability check, not a vehicle model.
    """
    out = list(v)
    n = len(out)
    frozen = frozen or [False] * n
    limit = 2.0 * a_max * ds
    for _ in range(passes):
        for i in range(n):
            j = (i + 1) % n
            if out[j] ** 2 > out[i] ** 2 + limit:
                if not frozen[j]:
                    out[j] = (out[i] ** 2 + limit) ** 0.5
                elif not frozen[i]:
                    out[i] = max(out[i], max(0.0, out[j] ** 2 - limit) ** 0.5)
        for i in range(n - 1, -1, -1):
            j = (i - 1) % n
            if out[j] ** 2 > out[i] ** 2 + limit:
                if not frozen[j]:
                    out[j] = (out[i] ** 2 + limit) ** 0.5
                elif not frozen[i]:
                    out[i] = max(out[i], max(0.0, out[j] ** 2 - limit) ** 0.5)
    return out


def project_downward(v, *, a_max, ds, frozen=None):
    """One-sided feasibility projection: only ever lowers the faster endpoint.

    Iterated to convergence, unlike :func:`limit_acceleration`. Cannot undo an
    external speed ceiling and cannot write frozen memory. A 1e-3 m/s^2 reserve
    keeps a profile feasible after float32 serialisation.
    """
    out = [float(value) for value in v]
    n = len(out)
    if n < 2 or ds <= 0.0 or a_max <= 0.0:
        return out
    frozen = list(frozen or [False] * n)
    if len(frozen) != n:
        raise ValueError("frozen mask length must match speed profile")
    limit = 2.0 * max(0.0, a_max - 1e-3) * ds
    for _ in range(4 * n):
        changed = False
        for i in range(n):
            j = (i + 1) % n
            delta_sq = out[j] ** 2 - out[i] ** 2
            if delta_sq > limit + 1e-9 and not frozen[j]:
                out[j] = math.sqrt(max(0.0, out[i] ** 2 + limit))
                changed = True
            elif delta_sq < -limit - 1e-9 and not frozen[i]:
                out[i] = math.sqrt(max(0.0, out[j] ** 2 + limit))
                changed = True
        if not changed:
            break
    return out


def infeasible_edges(v, *, a_max, ds):
    """Count cyclic edges that still violate the gradient limit (diagnostics)."""
    n = len(v)
    limit = 2.0 * max(0.0, a_max - 1e-3) * ds
    return sum(
        1 for i in range(n)
        if abs(v[(i + 1) % n] ** 2 - v[i] ** 2) > limit + 1e-5
    )


def apply_ceiling(profile, ceiling):
    """Elementwise min against a local upper envelope. ``None`` is a no-op."""
    if ceiling is None:
        return list(profile)
    if len(profile) != len(ceiling):
        raise ValueError("ceiling length differs from profile")
    return [min(float(a), float(b)) for a, b in zip(profile, ceiling)]
