"""A crashed lap must still teach the learner something.

Updating only at the lap boundary is correct while the car is racing. But a car
that spins and slides to a halt never reaches the finish line, so that rule
would discard the single lap with the most to say -- and the next run would
drive into the same corner at the same speed.

These tests cover the early settlement path: penalty lands, learning freezes,
post-crash garbage is discarded, and learning resumes once control returns.
"""

from types import SimpleNamespace

import pytest
import rclpy
from rclpy.time import Time

from l2l_msgs.msg import Attribution, SpeedProfile
from speed_optimizer.optimizer_node import OptimizerNode

N_SEGMENTS = 40
SEGMENT_LENGTH = 8.0
START_SPEED = 40.0
CRASH_SEGMENT = 20


class FakeClock:
    """Controllable time; the settle logic is a duration test."""

    def __init__(self):
        self.seconds = 0.0

    def now(self):
        return Time(nanoseconds=int(self.seconds * 1e9))


@pytest.fixture
def node():
    rclpy.init()
    n = OptimizerNode()
    clock = FakeClock()
    n.get_clock = lambda: clock
    n._clock = clock

    profile = SpeedProfile()
    profile.lap = 1
    profile.segment_length_m = SEGMENT_LENGTH
    profile.v_mem = [START_SPEED] * N_SEGMENTS
    profile.v_cmd = [START_SPEED] * N_SEGMENTS
    n.on_profile(profile)
    n.lap = 1
    yield n
    n.destroy_node()
    rclpy.shutdown()


def position(segment, lap=1, speed=40.0):
    return SimpleNamespace(segment=segment, lap=lap, speed=speed)


def risk(segment, r_max, **channels):
    """A complete RiskReport stand-in.

    on_risk now records every channel for the lap snapshot, so a fake that
    carries only r_max no longer stands in for the real message. Defaults put
    the per-channel evidence at r_max, which is what a single dominant channel
    looks like.
    """
    fields = dict.fromkeys(
        ("r_tracking", "r_boundary", "r_stability", "r_actuator", "r_feasibility"),
        r_max,
    )
    fields.update(throttle_frac=0.5, brake_frac=0.0, beta=0.0, yaw_rate=0.0,
                  speed_error=0.0)
    fields.update(channels)
    return SimpleNamespace(segment=segment, r_max=r_max, **fields)


def attribution(segment, state, lost=False):
    msg = Attribution()
    msg.segment = segment
    msg.state = state
    msg.s = segment * SEGMENT_LENGTH
    msg.reason = "spin" if lost else "clean"
    msg.loss_of_control = lost
    return msg


def drive_clean_approach(node):
    """Lay down a normal lap up to the crash segment."""
    for seg in range(CRASH_SEGMENT):
        node.on_risk(risk(seg, 0.3))
        node.on_attribution(attribution(seg, Attribution.VALID))
        node.on_position(position(seg))


def test_crash_settles_the_lap_without_a_finish_line(node):
    drive_clean_approach(node)

    # The spin: risk saturates and attribution flags loss of control.
    node.on_risk(risk(CRASH_SEGMENT, 1.5))
    node.on_position(position(CRASH_SEGMENT, speed=4.8))

    before = list(node.v_mem)
    for tick in range(8):
        node._clock.seconds = tick * 0.5
        node.on_attribution(attribution(CRASH_SEGMENT, Attribution.UNSAFE, lost=True))

    assert node.crash_frozen, "crash never settled; learning would hang forever"
    assert node.v_mem[CRASH_SEGMENT] < before[CRASH_SEGMENT], (
        "the crash segment was not penalised"
    )


def test_penalty_reaches_the_corner_entry_not_just_the_spin_point(node):
    """Risk lags its cause: the car entered too fast, it spun later."""
    drive_clean_approach(node)
    node.on_risk(risk(CRASH_SEGMENT, 1.5))
    node.on_position(position(CRASH_SEGMENT, speed=4.8))

    before = list(node.v_mem)
    for tick in range(8):
        node._clock.seconds = tick * 0.5
        node.on_attribution(attribution(CRASH_SEGMENT, Attribution.UNSAFE, lost=True))

    upstream = CRASH_SEGMENT - 3
    assert node.v_mem[upstream] < before[upstream], (
        "approach to the crash was left untouched; the car would enter at the "
        "same speed next lap"
    )


def test_settles_only_once_and_freezes(node):
    drive_clean_approach(node)
    node.on_risk(risk(CRASH_SEGMENT, 1.5))
    node.on_position(position(CRASH_SEGMENT, speed=4.8))

    for tick in range(8):
        node._clock.seconds = tick * 0.5
        node.on_attribution(attribution(CRASH_SEGMENT, Attribution.UNSAFE, lost=True))
    settled = list(node.v_mem)

    # Everything after the crash describes nothing about any segment.
    for tick in range(8, 40):
        node._clock.seconds = tick * 0.5
        node.on_risk(risk(CRASH_SEGMENT, 1.5))
        node.on_attribution(attribution(CRASH_SEGMENT, Attribution.UNSAFE, lost=True))

    assert node.v_mem == settled, "memory kept moving while the car was wrecked"


def test_lap_crossing_while_frozen_does_not_apply_garbage(node):
    drive_clean_approach(node)
    node.on_risk(risk(CRASH_SEGMENT, 1.5))
    node.on_position(position(CRASH_SEGMENT, speed=4.8))
    for tick in range(8):
        node._clock.seconds = tick * 0.5
        node.on_attribution(attribution(CRASH_SEGMENT, Attribution.UNSAFE, lost=True))
    settled = list(node.v_mem)

    # Car is dragged across the line during a reset.
    node.on_position(position(0, lap=2))
    assert node.v_mem == settled
    assert node.lap == 2


def test_learning_resumes_after_control_returns(node):
    drive_clean_approach(node)
    node.on_risk(risk(CRASH_SEGMENT, 1.5))
    node.on_position(position(CRASH_SEGMENT, speed=4.8))
    for tick in range(8):
        node._clock.seconds = tick * 0.5
        node.on_attribution(attribution(CRASH_SEGMENT, Attribution.UNSAFE, lost=True))
    assert node.crash_frozen

    node._clock.seconds = 30.0
    node.on_attribution(attribution(CRASH_SEGMENT, Attribution.VALID, lost=False))
    assert not node.crash_frozen, "learning never resumed after recovery"
    assert not node.worst_risk, "stale crash evidence carried into the next lap"
