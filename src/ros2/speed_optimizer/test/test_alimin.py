import math

from speed_optimizer.alimin import (
    fuzzy_acceleration_increment,
    update_acceleration_limits,
    velocity_profile_from_alim,
)


def test_fuzzy_increment_reaches_published_calm_limit():
    assert math.isclose(fuzzy_acceleration_increment(0.1, 0.05, 3.0), 0.9)


def test_fuzzy_increment_penalizes_large_rms_error():
    assert math.isclose(fuzzy_acceleration_increment(0.4, 0.25, 20.0), -0.6)


def test_acceleration_profile_saturates():
    updated = update_acceleration_limits([16.8], [0.1], [0.05], [3.0])
    assert updated == [17.0]


def test_cyclic_speed_profile_respects_lateral_limit():
    alim = [6.0] * 64
    curvature = [0.004 + 0.003 * (1.0 + math.sin(2.0 * math.pi * i / 64)) for i in range(64)]
    speed = velocity_profile_from_alim(alim, curvature, ds=8.0, v_max=75.0)
    assert max(speed) <= 75.0
    assert all(v * v * k <= a + 1e-6 for v, k, a in zip(speed, curvature, alim))
    for i in range(len(speed)):
        j = (i + 1) % len(speed)
        ax = math.sqrt(max(0.0, alim[i] ** 2 - (speed[i] ** 2 * curvature[i]) ** 2))
        assert speed[j] ** 2 - speed[i] ** 2 <= 2.0 * ax * 8.0 + 1e-5


def test_speed_profile_ceiling_is_respected():
    alim = [8.0] * 16
    curvature = [0.001] * 16
    ceilings = [75.0] * 16
    ceilings[5] = 20.0
    speed = velocity_profile_from_alim(
        alim, curvature, ds=8.0, v_max=75.0, speed_ceiling=ceilings
    )
    assert speed[5] <= 20.0
    assert all(v <= c + 1e-6 for v, c in zip(speed, ceilings))


def test_speed_profile_rejects_bad_ceiling_length():
    try:
        velocity_profile_from_alim([8.0, 8.0], [0.01, 0.01], 8.0, speed_ceiling=[20.0])
    except ValueError as exc:
        assert "segment count" in str(exc)
    else:
        raise AssertionError("mismatched local speed ceilings were accepted")
