"""Recovery from a spin, and the deadlock that kept the car on the ground.

Before this existed the controller kept commanding the racing reference into a
spinning car -- full throttle, full opposite lock -- which prolonged the slide.
Worse, once the car finally stopped it sat in whatever gear it crashed in: the
downshift rule required speed > 2 m/s, so below that it could never drop to a
gear with enough torque to pull away. The run was over and nothing said so.
"""

import math

import pytest
import rclpy

from lvms_control.follower import LvmsFollower


@pytest.fixture
def car():
    rclpy.init()
    node = LvmsFollower()
    node.speed = 40.0
    node.beta = 0.0
    node.yaw_rate = 0.0
    node.engine_rpm = 5500.0
    node.current_gear = 4
    yield node
    node.destroy_node()
    rclpy.shutdown()


def spin(node, beta_deg=175.0, yaw_rate=-3.31, speed=8.0):
    node.beta = math.radians(beta_deg)
    node.yaw_rate = yaw_rate
    node.speed = speed


def test_normal_driving_is_not_recovery(car):
    # LVMS at racing speed: a couple of degrees of sideslip, gentle yaw.
    car.beta, car.yaw_rate, car.speed = math.radians(2.5), 0.25, 45.0
    assert not car.is_out_of_control()
    car.update_recovery(0.0)
    assert not car.recovering


def test_recorded_spin_triggers_recovery(car):
    spin(car)
    car.update_recovery(0.0)
    assert car.recovering


def test_rolling_backwards_slowly_is_not_a_spin(car):
    """The loop that made the car hop between recovery and launch forever.

    Stopped across the banking, gravity pulls the car back down the slope. That
    reads beta ~ -174 deg, same as a spin, but at walking pace. Calling it a
    spin meant: recover, downshift, hand back to launch, roll back, recover --
    four times in eight seconds in the recorded run, never moving.
    """
    car.beta, car.yaw_rate, car.speed = math.radians(-174.0), -0.06, 1.0
    assert not car.is_out_of_control()
    car.update_recovery(0.0)
    assert not car.recovering


def test_spin_at_racing_speed_still_detected(car):
    """Raising the speed gate must not blind it to a real spin."""
    car.beta, car.yaw_rate, car.speed = math.radians(174.0), -0.2, 30.0
    assert car.is_out_of_control()


def test_high_yaw_rate_detected_even_when_slow(car):
    """A car rotating hard is spinning whatever its translational speed."""
    car.beta, car.yaw_rate, car.speed = math.radians(10.0), -3.31, 3.0
    assert car.is_out_of_control()


def test_recovery_closes_throttle_and_brakes(car):
    """The old behaviour was full throttle into a sideways car."""
    spin(car)
    car.update_recovery(0.0)
    throttle, brake, _ = car.recovery_command(0.0)
    assert throttle == 0.0
    assert brake > 0.0


def drive_gearbox(car, target, step=0.02, limit=600):
    """Run pulse_shift until the gearbox reaches ``target``.

    Stands in for the simulator, which only acts on a *change* in the commanded
    gear -- so this adopts the command exactly on the pulse edge.
    """
    t = 0.0
    for _ in range(limit):
        commanded = car.pulse_shift(target, t)
        if car.shift_phase == "PULSE" and commanded != car.current_gear:
            car.current_gear = commanded
        if car.current_gear == target:
            return t
        t += step
    return None


def test_pulse_shift_goes_down_as_well_as_up(car):
    """The launch sequencer this replaced only ever shifted up.

    That is why a car which stopped in 4th stayed there: launch mode held the
    gear, and the normal gearbox branch never ran while launch was armed.
    """
    car.current_gear = 4
    assert drive_gearbox(car, 1) is not None
    assert car.current_gear == 1

    car.shift_phase = "READY"
    assert drive_gearbox(car, 4) is not None
    assert car.current_gear == 4


def test_pulse_shift_returns_to_actual_gear_between_requests(car):
    """Each shift needs a fresh edge, so the command must drop back."""
    car.current_gear = 4
    commands = [car.pulse_shift(1, t * 0.02) for t in range(40)]
    assert 3 in commands, "never requested a downshift"
    assert 4 in commands, "never returned to the actual gear; no second edge"


def test_recovery_holds_until_first_gear(car):
    """Handing off in 4th is what left the car stranded."""
    spin(car)
    car.update_recovery(0.0)
    car.launch_mode = False

    # Settled, but still in 4th: must not hand over yet.
    car.beta, car.yaw_rate, car.speed = 0.0, 0.0, 2.0
    car.current_gear = 4
    car.update_recovery(4.0)
    assert car.recovering, "handed off to launch while still in 4th gear"

    car.current_gear = 1
    car.update_recovery(5.0)
    assert not car.recovering
    assert car.launch_mode, "launch never re-armed; the car cannot start again"
    assert car.shift_phase == "READY"


def test_recovery_stays_while_still_sliding(car):
    spin(car)
    car.update_recovery(0.0)
    car.current_gear = 1
    car.update_recovery(1.0)
    assert car.recovering


def test_stopped_car_can_downshift(car):
    """The deadlock: stopped, high gear, and the old rule forbade downshifting.

    speed > 2 m/s used to gate the downshift, so a car that came to rest in 4th
    could never reach a gear with enough torque, and could never exceed 2 m/s
    to earn the downshift. It sat there at full throttle indefinitely.
    """
    car.speed = 0.5
    car.engine_rpm = 900.0
    car.current_gear = 4

    for _ in range(6):
        car.current_gear = car.normal_gear()
    assert car.current_gear == 1, "stopped car is still stuck in a high gear"


def test_gearbox_still_upshifts_normally(car):
    car.speed = 45.0
    car.engine_rpm = 7000.0
    car.current_gear = 3
    assert car.normal_gear() == 4


def test_gearbox_holds_in_the_normal_rev_band(car):
    car.speed = 45.0
    car.engine_rpm = 5500.0
    car.current_gear = 4
    assert car.normal_gear() == 4
