from speed_optimizer.risk_censored import (
    barrier_log_step,
    execution_support_weight,
    should_reclassify_as_learning_valid,
    weight_positive_update,
)


UNSAFE, SATURATED, VALID = 3, 2, 4


def classify(**kwargs):
    defaults = dict(
        state=UNSAFE,
        unsafe_state=UNSAFE,
        saturated_state=SATURATED,
        samples=20,
        min_samples=8,
        safety_peak=0.2,
        feasibility_peak=1.5,
        shortfall_samples=0,
        loss_of_control=False,
    )
    defaults.update(kwargs)
    return should_reclassify_as_learning_valid(**defaults)


def test_feasibility_only_unsafe_is_reclassified_for_learning():
    assert classify()


def test_physical_risk_at_clear_boundary_is_not_reclassified():
    assert not classify(safety_peak=0.8001)


def test_loss_of_control_is_never_reclassified():
    assert not classify(loss_of_control=True)


def test_under_sampled_segment_is_not_reclassified():
    assert not classify(samples=7)


def test_saturated_full_throttle_shortfall_is_reclassified():
    assert classify(
        state=SATURATED,
        feasibility_peak=0.7,
        shortfall_samples=3,
    )


def test_saturated_without_measured_shortfall_is_not_reclassified():
    assert not classify(
        state=SATURATED,
        feasibility_peak=0.0,
        shortfall_samples=0,
    )


def test_other_attribution_states_are_unchanged():
    assert not classify(state=VALID)


def test_barrier_step_has_residual_direction_and_stays_inside_bounds():
    up = barrier_log_step(74.9, 5.0, 75.0, 2.0, 6.9534)
    down = barrier_log_step(5.1, 5.0, 75.0, -2.0, 6.9534)
    assert 0.0 < up < 0.1
    assert -0.1 < down < 0.0


def test_barrier_step_does_not_stall_at_lower_bound_when_learning_up():
    assert barrier_log_step(5.0, 5.0, 75.0, 1.0, 6.9534) > 0.0


def test_asymmetric_barrier_uses_independent_downward_gain():
    symmetric = barrier_log_step(30.0, 5.0, 75.0, -0.8, 6.9534)
    asymmetric = barrier_log_step(
        30.0, 5.0, 75.0, -0.8, 6.9534, gain_down_mps=2.5
    )
    upward = barrier_log_step(
        30.0, 5.0, 75.0, 0.8, 6.9534, gain_down_mps=2.5
    )
    assert symmetric < asymmetric < 0.0
    assert upward == barrier_log_step(30.0, 5.0, 75.0, 0.8, 6.9534)
    assert 5.0 < 30.0 + asymmetric < 75.0


def test_barrier_step_is_zero_for_zero_residual_or_no_headroom():
    assert barrier_log_step(30.0, 5.0, 75.0, 0.0, 6.9534) == 0.0
    assert barrier_log_step(75.0, 5.0, 75.0, 1.0, 6.9534) == 0.0
    assert barrier_log_step(5.0, 5.0, 75.0, -1.0, 6.9534) == 0.0


def test_execution_support_weight_is_one_at_zero_error_without_saturation():
    assert execution_support_weight(0.0, 0.4) == 1.0


def test_execution_support_weight_tapers_positive_tracking_error():
    assert abs(execution_support_weight(3.0, 0.4) - 0.3678794412) < 1e-9


def test_execution_support_weight_censors_full_throttle():
    assert execution_support_weight(0.0, 0.95) == 0.0


def test_execution_support_weight_does_not_penalize_overspeed():
    assert execution_support_weight(-2.0, 0.4) == 1.0


def test_execution_confidence_weights_only_positive_step():
    assert weight_positive_update(2.0, 0.25) == 0.5
    assert weight_positive_update(-2.0, 0.25) == -2.0
    assert weight_positive_update(2.0, 4.0) == 2.0
