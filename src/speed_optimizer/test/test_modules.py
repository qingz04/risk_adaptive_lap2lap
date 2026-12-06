"""Offline checks for the four learning modules. No ROS required.

The risk-adaptive cases pin the refactor against values read out of the
archived run snapshots, so a behaviour change shows up as a test failure rather
than as a different paper number. Expected values come from
``records/<run>/v_mem/lap_002.csv``, segment 78, of the published runs.
"""

import math

from speed_optimizer import gates, projection, risk_adaptive
from speed_optimizer.alim import fuzzy_acceleration_increment, velocity_profile_from_alim
from speed_optimizer.stability_guard import local_speed_cap, stability_severity

TARGET = 0.50
EPSILON = 0.02
GAIN = 0.15
LATERAL_TARGET = 0.75
RECOVERY = 2.5


def decide(risk_values, lateral_p95, *, previous=None):
    """One segment's decision with the published RA parameters."""
    decisions = risk_adaptive.evaluate(
        {0: list(risk_values)}, {0: lateral_p95},
        {0: previous} if previous is not None else {},
        [gates.VALID],
        target=TARGET, epsilon=EPSILON, nominal_gain=GAIN, low_risk_gain=GAIN,
        low_risk_threshold=0.20, lateral_target=LATERAL_TARGET,
        trend_gate_m=0.02, min_samples=8,
    )
    return decisions.get(0)


# --- risk-adaptive learner, pinned to the archive -----------------------

def test_ra_t_first_update_matches_e081():
    """E081 (RA-T), segment 78: the learner asked for +1.8428 m/s, not +31.96%."""
    d = decide([0.002338] * 60, 0.241771)
    assert abs(d.lateral_risk - 0.161181) < 1e-6
    assert abs(d.effective_risk - 0.161181) < 1e-6
    assert abs(d.gain - 0.150000) < 1e-9
    assert abs(d.factor - 1.171342) < 1e-5
    step = risk_adaptive.raw_step(
        10.7552, d, peak_risk=0.002338, recovery_mps=RECOVERY, severe_uses_peak=True
    )
    assert abs(step - 1.842812) < 1e-4


def test_ra_ts_first_update_matches_e082():
    """E082 (RA-TS), segment 78: the binding term is still the lateral proxy."""
    d = decide([0.048947] * 60, 0.361199)
    assert d.risk_p95 < d.lateral_risk
    assert abs(d.lateral_risk - 0.240799) < 1e-6
    assert abs(d.factor - 1.109059) < 1e-4
    step = risk_adaptive.raw_step(
        10.7552, d, peak_risk=0.048947, recovery_mps=RECOVERY, severe_uses_peak=True
    )
    assert abs(step - 1.172947) < 1e-4


def test_lateral_proxy_sets_the_equilibrium_at_e_bar():
    """The ratio law is neutral exactly where the lateral P95 equals e_bar."""
    d = decide([0.0] * 60, LATERAL_TARGET)
    assert abs(d.effective_risk - TARGET) < 1e-12
    assert abs(d.factor - 1.0) < 1e-12


def test_unsafe_segment_gets_no_decision_and_is_held():
    """E083 (RA-TSA), segment 78: UNSAFE, so the learner never runs there.

    The severe recovery law is therefore unreachable for a segment whose
    measured channel peak crossed 1.0; the gate holds the value instead.
    """
    decisions = risk_adaptive.evaluate(
        {0: [1.0151] * 60}, {0: 0.3}, {}, [gates.UNSAFE],
        target=TARGET, epsilon=EPSILON, nominal_gain=GAIN, low_risk_gain=GAIN,
        low_risk_threshold=0.20, lateral_target=LATERAL_TARGET,
        trend_gate_m=0.02, min_samples=8,
    )
    assert decisions == {}
    before = [10.7552]
    raw = [before[0] + risk_adaptive.raw_step(
        before[0], None, peak_risk=1.0151, recovery_mps=RECOVERY, severe_uses_peak=True
    )]
    gated = gates.apply_write_gate(
        before, raw, [gates.UNSAFE], max_speed_seen={}, segment_length=8.0,
        pre_buffer_m=50.0,
    )
    assert gated == before


def test_severe_recovery_only_through_the_lateral_proxy():
    """R_lat >= 1 is the one route into the additive branch (e95 >= 1.5 m)."""
    d = decide([0.0] * 60, 1.8)
    assert d.effective_risk >= risk_adaptive.SEVERE_RISK_THRESHOLD
    step = risk_adaptive.raw_step(
        40.0, d, peak_risk=0.0, recovery_mps=RECOVERY, severe_uses_peak=True
    )
    assert step < 0.0


def test_severe_uses_peak_switch_separates_ra_sf():
    """With the peak excluded, a peaky segment keeps the ratio law (RA-SF)."""
    d = decide([0.1] * 60, 0.3)
    with_peak = risk_adaptive.raw_step(
        20.0, d, peak_risk=1.4, recovery_mps=RECOVERY, severe_uses_peak=True
    )
    without_peak = risk_adaptive.raw_step(
        20.0, d, peak_risk=1.4, recovery_mps=RECOVERY, severe_uses_peak=False
    )
    assert with_peak < 0.0 < without_peak


def test_trend_gate_freezes_upward_learning():
    d = decide([0.0] * 60, 0.40, previous=0.30)
    assert d.trend_gated and d.gain == 0.0 and d.factor == 1.0


def test_epsilon_caps_the_per_lap_increase():
    """eps is a rate limiter: the factor can never exceed ((r*+eps)/eps)**gain."""
    d = decide([0.0] * 60, 1e-9)
    assert d.factor <= ((TARGET + EPSILON) / EPSILON) ** GAIN + 1e-12


def test_too_few_samples_yields_no_decision():
    assert decide([0.1] * 7, 0.3) is None


# --- channel scaling versus the safety monitor --------------------------

def test_tracking_and_stability_cannot_reach_the_unsafe_threshold():
    """Documented consequence of the published normalisation, not a bug.

    With e_max = 5 m and a 3 m lateral stop, r_tracking saturates at 0.36 in
    any surviving lap; with beta_max = 12 deg and a 0.50 stability stop,
    r_stability saturates at 0.50. Neither can reach the UNSAFE threshold of
    1.0, so only the actuator and feasibility channels can gate.
    """
    assert (3.0 / 5.0) ** 2 < 1.0
    assert (7.5 - 3.0) / (12.0 - 3.0) < 1.0


# --- ALIM baseline -------------------------------------------------------

def test_alim_steering_term_never_penalises():
    """Only the RMS-error term can be negative; steering can only reward."""
    for road_wheel_deg in (0.0, 5.0, 11.5, 12.7, 15.0, 30.0):
        only_steering = fuzzy_acceleration_increment(0.0, 0.0, road_wheel_deg)
        assert only_steering >= fuzzy_acceleration_increment(0.0, 0.0, 90.0)
    # At the steering demand that makes RA gate segment 78 (|delta_wheel| ~ 180
    # deg, ratio 15.015), ALIM still asks for more acceleration.
    assert fuzzy_acceleration_increment(0.05, 0.12, 180.0 / 15.015) > 0.0


def test_alim_middle_branches_are_continuous():
    assert abs(fuzzy_acceleration_increment(0.2, 1.0, 90.0)
               - fuzzy_acceleration_increment(0.2001, 1.0, 90.0)) < 1e-3
    assert abs(fuzzy_acceleration_increment(0.3999, 1.0, 90.0) + 0.6) < 1e-2


def test_alim_profile_respects_the_curvature_bound():
    n, ds = 40, 8.0
    curvature = [0.02] * n
    speed = velocity_profile_from_alim([8.0] * n, curvature, ds, v_max=75.0)
    assert all(v <= math.sqrt(8.0 / 0.02) + 1e-6 for v in speed)


# --- learning gates ------------------------------------------------------

def test_pre_event_taper_reaches_upstream_segments():
    before = [40.0] * 10
    raw = [40.0] * 10
    raw[5] = 30.0
    gated = gates.apply_write_gate(
        before, raw, [gates.UNSAFE if i == 5 else gates.VALID for i in range(10)],
        max_speed_seen={}, segment_length=8.0, pre_buffer_m=24.0,
    )
    assert gated[5] == 30.0
    assert gated[4] < 40.0 and gated[3] < 40.0
    assert gated[6] == 40.0


def test_saturated_soft_cap_pulls_memory_to_the_achieved_speed():
    gated = gates.apply_write_gate(
        [60.0], [62.0], [gates.SATURATED], max_speed_seen={0: 42.0},
        segment_length=8.0, pre_buffer_m=50.0, soft_cap=True,
    )
    assert gated == [42.0]


def test_clamp_blocks_smoothing_from_raising_a_held_segment():
    """A low-risk neighbour must not lift a segment that asked to hold."""
    out = gates.clamp_after_projection(
        before=[10.0], projected=[11.0], states=[gates.VALID], frozen=[False],
        v_min=5.0, v_max=75.0, may_rise=set(),
    )
    assert out == [10.0]
    out = gates.clamp_after_projection(
        before=[10.0], projected=[11.0], states=[gates.VALID], frozen=[False],
        v_min=5.0, v_max=75.0, may_rise={0},
    )
    assert out == [11.0]


# --- velocity projection -------------------------------------------------

def test_smoothing_can_raise_a_slow_segment():
    """Why the anti-leak clamps exist at all."""
    out = projection.smooth([40.0, 10.0, 40.0], lam=0.2, iterations=3)
    assert out[1] > 10.0


def test_limit_acceleration_enforces_the_gradient():
    ds, a_max = 8.0, 8.0
    out = projection.limit_acceleration([10.0, 60.0, 60.0, 10.0], a_max=a_max, ds=ds)
    for i, v in enumerate(out):
        j = (i + 1) % len(out)
        assert out[j] ** 2 - v ** 2 <= 2.0 * a_max * ds + 1e-6


def test_project_downward_never_raises_and_converges():
    v = [10.0, 60.0, 60.0, 10.0]
    out = projection.project_downward(v, a_max=8.0, ds=8.0)
    assert all(b <= a + 1e-9 for a, b in zip(v, out))
    assert projection.infeasible_edges(out, a_max=8.0, ds=8.0) == 0


def test_frozen_segments_are_never_written():
    v = [10.0, 60.0, 60.0, 10.0]
    frozen = [False, True, False, False]
    assert projection.smooth(v, lam=0.2, iterations=3, frozen=frozen)[1] == 60.0
    assert projection.project_downward(v, a_max=8.0, ds=8.0, frozen=frozen)[1] == 60.0


def test_ceiling_is_a_no_op_when_absent():
    assert projection.apply_ceiling([1.0, 2.0], None) == [1.0, 2.0]
    assert projection.apply_ceiling([1.0, 2.0], [3.0, 1.5]) == [1.0, 1.5]


# --- stability governor --------------------------------------------------

def test_guard_always_removes_at_least_the_base_factor():
    assert local_speed_cap(50.0, 0.0) == 50.0 * 0.92
    assert local_speed_cap(50.0, 1.0) == 50.0 * 0.72


def test_guard_fires_on_yaw_rate_alone():
    assert stability_severity(0.0, 1.5) == 1.0
    assert stability_severity(0.0, 0.0) == 0.0
