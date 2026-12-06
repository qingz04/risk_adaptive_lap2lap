"""Bring up the lap-to-lap learning stack.

    ros2 launch experiment_manager learning.launch.py track:=monza
    ros2 launch experiment_manager learning.launch.py track:=monza learning:=false

``learning:=false`` runs the execution layer alone -- constant speed, no memory
updates -- which is the right way to verify path following before letting a
learner change the speed.

Prefer ``scripts/run_experiment.py configs/<arm>.yaml``, which fills these
arguments from a config file so an experiment arm is one reviewable artifact.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Properties of the circuit, not of the experiment. The ENU origin in
# particular is a frame definition: fix it once per circuit and never re-derive
# it from a live fix, or s = 0 lands somewhere different every run.
#
# lateral_max is track-dependent because r_tracking normalises against it. 2 m
# suits a wide oval; on a road course whose reference is a driven centre line
# it is far too tight and the car is labelled UNSAFE before it moves.
TRACKS = {
    "monza": {
        # Centre line recorded by driving the circuit, not a model-optimised
        # racing line: it keeps margin on both sides, and being recorded from
        # the GNSS antenna the antenna-to-CoM offset cancels when the follower
        # tracks it. monza_track.csv is the shifted TUM racing line and hugs
        # the edge -- pass it via path_file if you want it, but do not mix.
        "path": "monza_center.csv",
        "origin_lat": 45.61897371111377,
        "origin_lon": 9.281181732666187,
        "lateral_max": 5.0,
        "offtrack_lateral": 6.0,
    },
    "lvms": {
        "path": "lvms_track.csv",
        "origin_lat": 36.274499,
        "origin_lon": -115.012626,
        "lateral_max": 2.0,
        "offtrack_lateral": 4.0,
    },
}

# Forwarded verbatim to speed_optimizer. Defaults mirror the node's own.
OPTIMIZER_ARGS = [
    ("update_rule", "risk_adaptive", "risk_adaptive | alim_fuzzy"),
    ("a_max_mps2", "8.0", "profile gradient limit used by the shared projection [m/s^2]"),
    ("lambda_smooth", "0.2", "Laplacian smoothing coefficient"),
    ("smooth_iterations", "3", "smoothing sweeps per update"),
    ("post_envelope_kinematic_projection", "true", "one-sided feasibility projection after ceilings"),
    ("incident_speed_ceiling_file", "", "optional local upper envelope for memory [JSON]"),
    ("initial_profile_curvature_accel_mps2", "0.0", "curvature-feasible initial profile; 0 disables [m/s^2]"),
    ("initial_profile_speed_cap_mps", "0.0", "initial-profile straight-speed ceiling; 0 uses initial_speed"),
    ("learning_gates_enabled", "true", "attribution write gate and anti-leak clamps"),
    ("pre_event_buffer_m", "50.0", "taper an UNSAFE reduction this far upstream [m]"),
    ("saturated_soft_cap", "true", "pull SATURATED memory toward the achieved speed"),
    ("risk_channels_for_learning", "tracking,stability,actuator,feasibility",
     "channels the RA learner and the UNSAFE test may see"),
    ("risk_adaptive_target", "0.50", "target segment risk P95"),
    ("risk_adaptive_epsilon", "0.02", "risk floor; also caps the per-lap multiplicative step"),
    ("risk_adaptive_log_gain", "0.15", "log-domain gain near the risk target"),
    ("risk_adaptive_low_risk_log_gain", "0.15", "gain for low-risk segments; equal to nominal disables the taper"),
    ("risk_adaptive_low_risk_threshold", "0.20", "effective risk below which the low-risk gain applies"),
    ("risk_adaptive_lateral_target_m", "0.75", "lateral P95 set point folded into the risk ratio [m]"),
    ("risk_adaptive_lateral_min_samples", "8", "minimum lateral samples per segment"),
    ("risk_adaptive_min_samples", "8", "minimum risk samples per segment"),
    ("risk_adaptive_tracking_trend_gate_m", "0.02", "freeze upward learning when local P95 error rises this much [m]"),
    ("risk_adaptive_recovery_mps", "2.5", "additive reduction per unit of severe risk [m/s]"),
    ("risk_adaptive_severe_uses_peak", "true", "include the lap peak in the severe level; false is the RA-SF treatment"),
    ("alim_initial_mps2", "8.0", "ALIM initial acceleration envelope [m/s^2]"),
    ("alim_min_mps2", "1.0", "ALIM lower acceleration bound [m/s^2]"),
    ("alim_max_mps2", "17.0", "ALIM upper acceleration bound [m/s^2]"),
    ("alim_a1", "4.5", "ALIM fuzzy RMS-error slope, reconstructed"),
    ("alim_a2", "0.2666666667", "ALIM fuzzy acceptable RMS error, reconstructed [m]"),
    ("alim_learning_gain", "1.0", "scales the summed fuzzy increment; 1.0 is the historical law"),
    ("alim_error_scale", "1.0", "scale lateral-error inputs before the fuzzy update"),
    ("alim_buffer_s", "0.35", "ALIM feedback delay buffer [s]"),
    ("alim_steering_ratio", "15.015", "steering-wheel to road-wheel ratio for ALIM"),
    ("alim_learning_start_lap", "2", "completed laps before ALIM ILC activates"),
    ("alim_min_samples", "8", "minimum delayed samples per ALIM segment"),
    ("alim_use_attribution_gate", "false", "apply the attribution veto to ALIM updates"),
    ("stability_guard_enabled", "true", "runtime beta/yaw speed governor"),
    ("stability_guard_risk_threshold", "0.18", "severity needed to trigger the governor"),
    ("stability_guard_min_speed_mps", "15.0", "ignore stability warnings below this speed"),
    ("stability_guard_start_distance_m", "16.0", "begin the cap this far ahead [m]"),
    ("stability_guard_horizon_m", "48.0", "distance ahead to cap [m]"),
    ("stability_guard_base_factor", "0.92", "speed factor at the first warning"),
    ("stability_guard_max_reduction", "0.20", "extra reduction as stability risk rises"),
    ("crash_settle_s", "3.0", "hold time before a crashed lap is settled early [s]"),
]

# Forwarded verbatim to state_machine.
ATTRIBUTION_ARGS = [
    ("saturated_gate_enabled", "true", "assign SATURATED at all; independent of the channel list"),
]

# Everything else: geometry, execution layer, bookkeeping.
GENERAL_ARGS = [
    ("track", "monza", "circuit: " + " | ".join(sorted(TRACKS))),
    ("learning", "true", "false runs the execution layer only"),
    ("run_dir", "", "where to snapshot v_mem each lap; empty disables"),
    ("initial_speed", "15.0", "flat profile before any learning [m/s]"),
    # Set this ABOVE the circuit's known optimum so it never binds, then check
    # that it never did: a ceiling that binds is the result, and reports itself
    # as convergence.
    ("v_max", "75.0", "hard upper bound on v_mem [m/s]"),
    ("v_min", "5.0", "lower bound on v_mem [m/s]"),
    ("segment_length", "8.0", "spatial resolution of speed memory [m]"),
    ("reference_a_brake_mps2", "6.0", "reference preview braking deceleration [m/s^2]"),
    ("reference_curvature_window_m", "8.0", "window for the curvature estimate [m]"),
    ("lookahead_gain_s", "0.45", "Pure Pursuit speed-scaled lookahead gain [s]"),
    ("downshift_rpm", "1800.0", "gearbox downshift threshold [rpm]"),
    ("brake_actuator_effectiveness", "1.0", "brake actuator effectiveness scale"),
    ("positive_accel_feedforward_gain", "0.8", "throttle feedforward per positive v_cmd slope; 0 disables"),
    ("positive_accel_feedforward_cap_pct", "20.0", "cap on that feedforward [percentage points]"),
    ("full_course_yellow_flag", "9", "PAIRSim track_flag enum for Full Course Yellow"),
    ("full_course_yellow_speed_mps", "10.0", "v_cmd ceiling while live FCY is active"),
    # Keep both nodes on one GNSS source: a follower and a reference reading
    # different antennas disagree about where the car is by half a metre.
    ("gps_topic", "/novatel_bottom/fix", "GNSS position source"),
    ("imu_topic", "/novatel_bottom/imu/data", "body attitude source"),
    # Per-track overrides. Empty means "take it from the TRACKS table".
    ("path_file", "", "override the track's reference path CSV"),
    ("origin_lat", "", "override the ENU origin latitude [deg]"),
    ("origin_lon", "", "override the ENU origin longitude [deg]"),
    ("lateral_max", "", "override: lateral error at which r_tracking reaches 1 [m]"),
    ("offtrack_lateral", "", "override: lateral error counted as off-track [m]"),
]


def forwarded(args):
    return {name: LaunchConfiguration(name) for name, _, _ in args}


def launch_setup(context, *args, **kwargs):
    name = LaunchConfiguration("track").perform(context).strip().lower()
    if name not in TRACKS:
        raise RuntimeError(f"unknown track {name!r}; known: {', '.join(sorted(TRACKS))}")
    spec = TRACKS[name]
    data_dir = os.path.join(get_package_share_directory("racing_reference"), "data")

    def override(arg, key):
        raw = LaunchConfiguration(arg).perform(context).strip()
        return float(raw) if raw else spec[key]

    path_file = LaunchConfiguration("path_file").perform(context).strip()
    path_file = path_file or os.path.join(data_dir, spec["path"])
    if not os.path.isfile(path_file):
        raise RuntimeError(f"reference path not found: {path_file}")

    lateral_max = override("lateral_max", "lateral_max")
    offtrack_lateral = override("offtrack_lateral", "offtrack_lateral")

    geo = {
        "path_file": path_file,
        "origin_lat_deg": override("origin_lat", "origin_lat"),
        "origin_lon_deg": override("origin_lon", "origin_lon"),
        "gps_topic": LaunchConfiguration("gps_topic"),
        "imu_topic": LaunchConfiguration("imu_topic"),
    }
    print(
        f"[learning.launch] track={name} path={os.path.basename(path_file)} "
        f"lateral_max={lateral_max} offtrack={offtrack_lateral}"
    )

    execution_layer = [
        # Stub: publishes an unconstrained ceiling so racing_reference always
        # has a second input to min() and nothing special-cases a missing topic.
        Node(
            package="experiment_manager", executable="flag_constraint_node",
            output="screen",
            parameters=[{
                "full_course_yellow_value": LaunchConfiguration("full_course_yellow_flag"),
                "full_course_yellow_speed_mps": LaunchConfiguration("full_course_yellow_speed_mps"),
            }],
        ),
        Node(
            package="racing_reference", executable="reference_node", output="screen",
            parameters=[dict(
                geo,
                initial_speed_mps=LaunchConfiguration("initial_speed"),
                v_max_mps=LaunchConfiguration("v_max"),
                v_min_mps=LaunchConfiguration("v_min"),
                segment_length_m=LaunchConfiguration("segment_length"),
                a_brake_mps2=LaunchConfiguration("reference_a_brake_mps2"),
                curvature_window_m=LaunchConfiguration("reference_curvature_window_m"),
            )],
        ),
        # Pure Pursuit needs the path geometry for steering -- /l2l/v_cmd
        # carries speed only -- so the follower loads the same CSV. Both nodes
        # take it from one track selection on purpose.
        Node(
            package="lvms_control", executable="lvms_follower", output="screen",
            parameters=[dict(
                geo,
                lookahead_gain_s=LaunchConfiguration("lookahead_gain_s"),
                downshift_rpm=LaunchConfiguration("downshift_rpm"),
                brake_actuator_effectiveness=LaunchConfiguration("brake_actuator_effectiveness"),
                positive_accel_feedforward_gain=LaunchConfiguration("positive_accel_feedforward_gain"),
                positive_accel_feedforward_cap_pct=LaunchConfiguration("positive_accel_feedforward_cap_pct"),
            )],
        ),
    ]

    learning_layer = GroupAction(
        condition=IfCondition(LaunchConfiguration("learning")),
        actions=[
            Node(
                package="racing_measurement", executable="measurement_node",
                output="screen",
                parameters=[{
                    "lateral_max_m": lateral_max,
                    "offtrack_lateral_m": offtrack_lateral,
                }],
            ),
            Node(
                package="state_machine", executable="attribution_node", output="screen",
                parameters=[dict(
                    forwarded(ATTRIBUTION_ARGS),
                    risk_channels_for_learning=LaunchConfiguration("risk_channels_for_learning"),
                )],
            ),
            Node(
                package="speed_optimizer", executable="optimizer_node", output="screen",
                parameters=[dict(
                    forwarded(OPTIMIZER_ARGS),
                    initial_speed_mps=LaunchConfiguration("initial_speed"),
                    v_max_mps=LaunchConfiguration("v_max"),
                    v_min_mps=LaunchConfiguration("v_min"),
                    track_name=LaunchConfiguration("track"),
                    run_dir=LaunchConfiguration("run_dir"),
                )],
            ),
        ],
    )
    return execution_layer + [learning_layer]


def generate_launch_description():
    declarations = [
        DeclareLaunchArgument(n, default_value=d, description=h)
        for n, d, h in GENERAL_ARGS + OPTIMIZER_ARGS + ATTRIBUTION_ARGS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=launch_setup)])
