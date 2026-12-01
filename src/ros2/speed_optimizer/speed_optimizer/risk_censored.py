"""Pure helpers for cause-separated safety/feasibility learning."""

import math


def should_reclassify_as_learning_valid(
    *,
    state,
    unsafe_state,
    saturated_state,
    samples,
    min_samples,
    safety_peak,
    feasibility_peak,
    shortfall_samples,
    loss_of_control,
    clear_threshold=0.8,
):
    """Whether a write-gate label is caused only by censored speed tracking.

    This changes only the learner's evidence label. It must never be used by
    the external safety monitor or to alter the recorded attribution state.
    """
    if state not in (unsafe_state, saturated_state) or loss_of_control:
        return False
    if samples < min_samples or safety_peak > clear_threshold:
        return False
    feasibility_only_unsafe = (
        state == unsafe_state and feasibility_peak >= 1.0
    )
    persistent_speed_shortfall = (
        state == saturated_state and shortfall_samples > 0
    )
    return feasibility_only_unsafe or persistent_speed_shortfall


def barrier_log_step(
    speed, speed_min, speed_max, log_residual, gain_mps, gain_down_mps=None
):
    """Smoothly map a log-risk residual into available speed headroom.

    ``tanh`` keeps every finite update strictly inside the remaining box
    constraint. Unlike a fixed per-lap increment limit, the effective step
    adapts to both the residual and the distance to the physical memory bounds.
    """
    residual = float(log_residual)
    down_gain = gain_mps if gain_down_mps is None else gain_down_mps
    if residual == 0.0 or gain_mps <= 0.0 and residual > 0.0:
        return 0.0
    if residual > 0.0:
        headroom = max(0.0, float(speed_max) - float(speed))
        if headroom == 0.0:
            return 0.0
        step = headroom * math.tanh(gain_mps * residual / headroom)
        updated = float(speed) + step
        if updated >= float(speed_max):
            updated = math.nextafter(float(speed_max), float(speed))
        return updated - float(speed)
    if down_gain <= 0.0:
        return 0.0
    headroom = max(0.0, float(speed) - float(speed_min))
    if headroom == 0.0:
        return 0.0
    step = -headroom * math.tanh(down_gain * -residual / headroom)
    updated = float(speed) + step
    if updated <= float(speed_min):
        updated = math.nextafter(float(speed_min), float(speed))
    return updated - float(speed)


def execution_support_weight(speed_error_mps, throttle_frac, error_scale_mps=3.0):
    """Confidence that a low-risk sample actually exercised its speed command.

    Positive speed error means the command was not reached. At full throttle,
    the sample is censored with respect to that command even if measured
    lateral and stability channels are benign. The exponential term keeps the
    confidence continuous in speed error; this helper never affects negative
    learning or an external safety decision.
    """
    error = float(speed_error_mps)
    throttle = float(throttle_frac)
    scale = float(error_scale_mps)
    if not math.isfinite(error) or not math.isfinite(throttle):
        return 0.0
    if not math.isfinite(scale) or scale <= 0.0:
        raise ValueError("error_scale_mps must be finite and positive")
    if throttle >= 0.95:
        return 0.0
    return math.exp(-max(0.0, error) / scale)


def weight_positive_update(step_mps, confidence):
    """Weight upward exploration while leaving a safety-driven decrease intact."""
    step = float(step_mps)
    q = float(confidence)
    if not math.isfinite(step) or not math.isfinite(q):
        raise ValueError("step and confidence must be finite")
    q = min(1.0, max(0.0, q))
    return step * q if step > 0.0 else step
