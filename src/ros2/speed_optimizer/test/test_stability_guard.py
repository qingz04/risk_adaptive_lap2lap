from speed_optimizer.stability_guard import (
    impose_local_speed_cap,
    local_speed_cap,
    stability_severity,
)


def test_beta_or_yaw_can_trigger_stability_warning():
    assert stability_severity(0.22, 0.1) == 0.22
    assert stability_severity(0.0, 1.15) > 0.5


def test_speed_cap_tightens_monotonically_with_risk():
    low = local_speed_cap(30.0, 0.2)
    high = local_speed_cap(30.0, 1.0)
    assert 0.0 < high < low < 30.0


def test_local_cap_wraps_and_only_tightens():
    initial = [75.0] * 10
    initial[0] = 24.0
    updated = impose_local_speed_cap(initial, segment=9, cap_mps=20.0, ds=8.0, horizon_m=16.0)
    assert updated[9] == 20.0
    assert updated[0] == 20.0
    assert updated[1] == 20.0
    assert updated[2] == 75.0
    assert updated[0] <= initial[0]
