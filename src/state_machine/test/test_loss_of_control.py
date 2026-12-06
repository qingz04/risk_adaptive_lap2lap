"""Replay a recorded LVMS spin through the loss-of-control detector.

The samples below are copied from a real run where the car spun at roughly
53 m/s commanded, then sat sliding in place while the controller held full
throttle and full opposite lock. Nothing in the five risk channels describes
that state, and the lap never completes, so the run simply hangs.

The awkward part of the recording is the sideslip trace: 39, 175, 4, -32
degrees over four consecutive samples. The car sweeps through the whole circle
as it rotates, so an instantaneous threshold drops out every time it passes
straight ahead. That is why the condition latches.
"""

import math
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.time import Time

from state_machine.attribution_node import AttributionNode

# beta [deg], yaw_rate [rad/s], speed [m/s], throttle_frac -- from the real log.
SPIN = [
    (39.81, -3.31, 10.6, 1.0),
    (175.17, -0.44, 4.8, 1.0),
    (3.96, 0.32, 3.3, 1.0),
    (-31.91, 2.95, 7.9, 1.0),
]
V_CMD = 53.0


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = AttributionNode()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def sample(beta_deg, yaw_rate, speed, throttle, v_cmd=V_CMD):
    position = SimpleNamespace(
        s=1200.0, segment=150, speed=speed, v_cmd_now=v_cmd, v_mem_now=v_cmd,
        track_length=2452.9, lap=3, lap_valid=True,
    )
    risk = SimpleNamespace(
        beta=math.radians(beta_deg), yaw_rate=yaw_rate, throttle_frac=throttle,
        r_max=0.5, r_stability=0.5, speed_error=v_cmd - speed, segment=150, s=1200.0,
    )
    return position, risk


def at(seconds):
    return Time(nanoseconds=int(seconds * 1e9))


def reset(node):
    node.lost = False
    node.loss_clear_since = None
    node.incap_since = None


def test_spin_is_detected_and_stays_detected(node):
    """Every sample of the recorded spin must report loss of control."""
    reset(node)
    results = []
    for i, (beta, yaw, speed, throttle) in enumerate(SPIN):
        position, risk = sample(beta, yaw, speed, throttle)
        lost, reason = node.check_loss_of_control(position, risk, at(i * 0.5))
        results.append((beta, lost, reason))

    for beta, lost, reason in results:
        assert lost, f"beta={beta} deg reported in control: {reason}"


def test_latch_survives_passing_through_straight(node):
    """beta returning to ~0 mid-spin must not clear the condition.

    Without the latch the third sample (beta = 3.96 deg) looks perfectly normal
    and attribution flips back to VALID in the middle of a crash.
    """
    reset(node)
    position, risk = sample(175.17, -0.44, 4.8, 1.0)
    assert node.check_loss_of_control(position, risk, at(0.0))[0]

    position, risk = sample(3.96, 0.32, 3.3, 1.0)
    lost, reason = node.check_loss_of_control(position, risk, at(0.5))
    assert lost, "latch released while the car was still spinning"
    assert "recovering" in reason or "incapacitated" in reason


def test_recovery_requires_heading_and_speed_held(node):
    """Clearing needs the car pointing where it is going AND back up to speed."""
    reset(node)
    position, risk = sample(175.17, -0.44, 4.8, 1.0)
    node.check_loss_of_control(position, risk, at(0.0))

    # Pointing straight but still crawling: not recovered.
    position, risk = sample(2.0, 0.05, 6.0, 1.0)
    assert node.check_loss_of_control(position, risk, at(1.0))[0]

    # Up to speed, but the hold time has not elapsed yet.
    position, risk = sample(2.0, 0.05, 40.0, 0.5)
    assert node.check_loss_of_control(position, risk, at(2.0))[0]

    # Same conditions held past loss_clear_hold_s.
    position, risk = sample(2.0, 0.05, 40.0, 0.5)
    assert not node.check_loss_of_control(position, risk, at(5.0))[0]


def test_saturated_car_is_not_called_a_crash(node):
    """A car that simply cannot reach its target must stay SATURATED.

    42 m/s when asked for 60 is the textbook saturation case from the plan and
    must not be swallowed by the crash detector, or the SATURATED-versus-UNSAFE
    distinction the paper rests on would never be exercised.
    """
    reset(node)
    for i in range(10):
        position, risk = sample(1.5, 0.2, 42.0, 1.0, v_cmd=60.0)
        lost, reason = node.check_loss_of_control(position, risk, at(i * 0.5))
        assert not lost, f"saturated car misreported as loss of control: {reason}"


def test_normal_cornering_is_not_a_spin(node):
    """LVMS at racing speed: ~0.25 rad/s yaw and a few degrees of sideslip."""
    reset(node)
    for i in range(10):
        position, risk = sample(2.5, 0.25, 50.0, 0.6)
        lost, reason = node.check_loss_of_control(position, risk, at(i * 0.5))
        assert not lost, f"normal cornering misreported: {reason}"
