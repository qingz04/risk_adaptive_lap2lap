"""Risk-adaptive (RA) learner: update the speed memory from risk evidence.

Per segment and per lap:

    R_i      = P95 of max over the enabled channels of the instantaneous risk
    R_lat,i  = r* * (e95_i / e_bar)              lateral tracking-quality proxy
    R_eff,i  = max(R_i, R_lat,i)
    gain_i   = alpha(R_eff,i)                    see :func:`gain_for`
    v_i      <- v_i * ((r* + eps) / (R_eff,i + eps)) ** gain_i

and, when the severe level reaches 1.0, the additive recovery

    v_i      <- v_i - beta * (R_sev,i - 1)

Only VALID segments with enough risk samples and an observed local lateral P95
produce a decision at all; everything else is left to the learning gates.

Two things worth knowing before reading results, both preserved deliberately
from the published runs (see docs/ALGORITHM.md):

* ``R_lat`` carries a factor ``r*``, so it reaches the target exactly at
  ``e95 = e_bar``. ``e_bar`` is therefore the closed-loop set point.
* The severe branch is only reachable through ``R_lat >= 1``. A segment whose
  measured channel peak reaches 1.0 is labelled UNSAFE upstream, which means it
  has no decision here at all and is merely held by the gates.
"""

import math

from .gates import VALID, WARMUP

#: Severe level at which the additive recovery law replaces the ratio law.
SEVERE_RISK_THRESHOLD = 1.0

CHANNELS = ("tracking", "stability", "actuator", "feasibility")


def parse_channels(text):
    """``"tracking,stability"`` -> ``("tracking", "stability")``, validated."""
    channels = tuple(
        item.strip().lower() for item in str(text).split(",") if item.strip()
    )
    unknown = set(channels) - set(CHANNELS)
    if not channels or unknown:
        raise ValueError(
            f"risk channels must be a non-empty subset of {CHANNELS}; got {text!r}"
        )
    return channels


def channel_max(risk_msg, channels):
    """Instantaneous risk the learner sees: max over the enabled channels."""
    return max(float(getattr(risk_msg, f"r_{name}")) for name in channels)


def risk_p95(values):
    """95th percentile of a segment's risk samples."""
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(0.95 * (len(ordered) - 1)))]


def lateral_p95(values):
    """95th percentile of a segment's absolute lateral-error samples."""
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(0.95 * len(ordered)))]


def lateral_statistics(samples, states, *, n_segments, min_samples, require_valid=True):
    """Global and per-segment lateral P95 from VALID samples only.

    ``samples`` is a list of ``(segment, abs_lateral_m)``. WARMUP, transient,
    unsafe, saturated and missing samples do not calibrate the update. Returns
    ``(global_p95, {segment: local_p95})``; the global value is ``None`` and the
    per-segment map empty when the lap is too sparsely observed to trust, which
    suppresses the whole update for that lap.
    """
    eligible = _eligible(require_valid)
    valid = [
        lateral for seg, lateral in samples
        if 0 <= seg < len(states) and eligible(states[seg])
    ]
    if len(valid) < max(100, n_segments * 8):
        return None, {}
    valid.sort()
    global_p95 = valid[min(len(valid) - 1, int(0.95 * len(valid)))]

    by_segment = {}
    for seg, lateral in samples:
        if 0 <= seg < len(states) and eligible(states[seg]):
            by_segment.setdefault(seg, []).append(lateral)
    local = {
        seg: lateral_p95(values)
        for seg, values in by_segment.items()
        if len(values) >= min_samples
    }
    return global_p95, local


def gain_for(effective, *, nominal_gain, low_risk_gain, low_risk_threshold, target):
    """Log-domain gain: ``low_risk_gain`` well below target, tapering to nominal.

    With ``low_risk_gain == nominal_gain`` -- the setting used for every run in
    the paper -- this is a constant gain and the taper is inert.
    """
    if effective <= low_risk_threshold:
        return low_risk_gain
    if effective < target:
        fraction = (target - effective) / (target - low_risk_threshold)
        return nominal_gain + fraction * (low_risk_gain - nominal_gain)
    return nominal_gain


class Decision:
    """One segment's learning decision for one lap."""

    __slots__ = (
        "risk_p95", "lateral_p95", "lateral_risk", "effective_risk",
        "gain", "trend", "trend_gated", "below_target", "factor",
    )

    def __init__(self, **kwargs):
        for name in self.__slots__:
            setattr(self, name, kwargs[name])


def evaluate(
    risk_samples, local_lateral_p95, previous_lateral_p95, states, *,
    target, epsilon, nominal_gain, low_risk_gain, low_risk_threshold,
    lateral_target, trend_gate_m, min_samples, require_valid=True,
):
    """Decisions for every segment that qualifies this lap.

    A segment qualifies when it is VALID, has at least ``min_samples`` risk
    observations, and has an observed local lateral P95 -- risk evidence alone
    cannot justify a speed increase when path-tracking quality went unobserved.

    Upward learning freezes for one lap when the local lateral P95 rose by
    ``trend_gate_m`` or more while the effective risk was still below target.
    """
    eligible = _eligible(require_valid)
    decisions = {}
    for seg, values in risk_samples.items():
        if not 0 <= seg < len(states) or not eligible(states[seg]):
            continue
        if len(values) < min_samples:
            continue
        local = local_lateral_p95.get(seg)
        if local is None:
            continue

        risk = risk_p95(values)
        lateral_risk = target * (local / lateral_target)
        effective = max(risk, lateral_risk)

        previous = previous_lateral_p95.get(seg)
        trend = local - previous if previous is not None else 0.0
        trend_gated = (
            effective < target
            and previous is not None
            and trend >= trend_gate_m
        )

        gain = 0.0 if trend_gated else gain_for(
            effective,
            nominal_gain=nominal_gain,
            low_risk_gain=low_risk_gain,
            low_risk_threshold=low_risk_threshold,
            target=target,
        )
        factor = math.exp(gain * math.log((target + epsilon) / (effective + epsilon)))

        decisions[seg] = Decision(
            risk_p95=risk, lateral_p95=local, lateral_risk=lateral_risk,
            effective_risk=effective, gain=gain, trend=trend,
            trend_gated=trend_gated, below_target=effective < target, factor=factor,
        )
    return decisions


def raw_step(speed, decision, *, peak_risk, recovery_mps, severe_uses_peak):
    """Requested change in stored speed [m/s] for one segment.

    ``peak_risk`` is the lap maximum of the enabled-channel risk in that
    segment. With ``severe_uses_peak`` the severe level is
    ``max(peak, R_eff)``; otherwise the peak is ignored and only ``R_eff``
    can trigger recovery (the RA-SF treatment).
    """
    if decision is None:
        return 0.0
    severe = (
        max(peak_risk, decision.effective_risk) if severe_uses_peak
        else decision.effective_risk
    )
    if severe >= SEVERE_RISK_THRESHOLD:
        return -recovery_mps * (severe - SEVERE_RISK_THRESHOLD)
    return speed * (decision.factor - 1.0)


def _eligible(require_valid):
    """Which attribution states may calibrate an update.

    With the learning gates on, only VALID evidence counts. With them off the
    only exclusion is WARMUP, whose samples describe a standing start rather
    than the segment.
    """
    if require_valid:
        return lambda state: state == VALID
    return lambda state: state != WARMUP
