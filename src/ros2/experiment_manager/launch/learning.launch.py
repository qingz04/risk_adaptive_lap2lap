"""Bring up the full lap-to-lap learning stack.

Replaces chaining six `ros2 run` calls by hand. That pattern is fragile: in
`cd ... && source ... && ros2 run a & ros2 run b`, the `&&` binds only to the
first background job, so every later node runs in an unsourced shell and fails
with "package not found".

    ros2 launch experiment_manager learning.launch.py track:=monza
    ros2 launch experiment_manager learning.launch.py track:=lvms learning:=false
    ros2 launch experiment_manager learning.launch.py track:=monza update_rule:=naive

Set ``learning:=false`` to run the execution layer alone -- constant speed, no
memory updates -- which is the right way to verify path following before
letting a learner change the speed.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Everything here is a property of the circuit, not of the experiment. The ENU
# origin in particular is a frame definition: fix it once per circuit and never
# re-derive it from a live fix, or s = 0 lands somewhere different every run and
# nothing is comparable across runs.
#
# lateral_max is track-dependent because r_tracking normalises against it. 2 m
# suits a wide oval; on a road course where the reference is a driven centre
# line it is far too tight, and the car is labelled UNSAFE before it moves.
TRACKS = {
    "lvms": {
        "path": "lvms_track.csv",
        "origin_lat": 36.274499,
        "origin_lon": -115.012626,
        "lateral_max": 2.0,
        "offtrack_lateral": 4.0,
    },
    "monza": {
        # Centre line recorded by driving the circuit, not a model-optimised
        # racing line: it keeps margin on both sides, and because it was
        # recorded from the GNSS antenna the 0.50 m antenna-to-CoM offset
        # cancels when the follower tracks it. monza_track.csv is the shifted
        # TUM racing line and hugs the track edge -- pass it via path_file if
        # you want it, but do not mix the two.
        "path": "monza_center.csv",
        "origin_lat": 45.61897371111377,
        "origin_lon": 9.281181732666187,
        "lateral_max": 5.0,
        "offtrack_lateral": 6.0,
    },
}

ARGUMENTS = [
    ("track", "lvms", "circuit: " + " | ".join(sorted(TRACKS))),
    # Match the speed the car is already comfortable with; a learning run should
    # not also change the starting operating point.
    ("initial_speed", "15.0", "flat profile before any learning [m/s]"),
    # Set this ABOVE the circuit's known optimum so it never binds, then check
    # it never did: a ceiling that binds is the result, and reports itself as
    # convergence.
    ("v_max", "75.0", "hard upper bound on v_mem [m/s]; set above expected usable speed"),
    ("v_min", "5.0", "lower bound on v_mem [m/s]"),
    ("segment_length", "8.0", "spatial resolution of speed memory [m]"),
    ("reference_a_brake_mps2", "6.0", "reference-node preview braking deceleration [m/s^2]"),
    ("reference_curvature_window_m", "8.0", "track-distance window for reference curvature estimate [m]"),
    ("eta_up", "0.5", "upward exploration rate [m/s per lap]"),
    ("eta_down", "2.5", "downward rate; must exceed eta_up"),
    ("update_rule", "selective", "fixed | naive | decay | selective | history | tracking_adaptive | tracking_local_guard | risk_adaptive | risk_censored | risk_censored_barrier | alim_fuzzy"),
    ("memory_policy", "auto", "auto | selective | naive | decay | fixed; separates attribution/write policy from update_rule"),
    ("history_length", "3", "valid execution laps retained by History-Aware"),
    ("history_risk_trend_lambda", "2.0", "damping on rising risk trend"),
    ("history_speed_error_scale_mps", "1.0", "speed tracking scale for execution quality"),
    ("history_loc_drop_mps", "1.5", "extra downward step after confirmed loss of control"),
    ("history_max_step_up_mps", "1.5", "maximum History-Aware upward change per lap"),
    ("history_max_step_down_mps", "5.0", "maximum History-Aware downward change per lap"),
    ("tracking_p95_target_m", "0.19", "tracking-adaptive full-step P95 lateral target [m]"),
    ("tracking_p95_limit_m", "0.24", "tracking-adaptive taper limit [m]"),
    ("tracking_min_eta_scale", "0.40", "tracking-adaptive minimum scale on eta_up"),
    ("tracking_local_downshift_limit_m", "0.37", "local P95 threshold for a tracking-driven speed-memory reduction [m]"),
    ("tracking_local_downshift_mps", "0.25", "local tracking-driven speed-memory reduction [m/s per valid lap]"),
    ("tracking_local_min_samples", "8", "minimum prior-lap valid tracking samples per segment"),
    ("risk_adaptive_target", "0.50", "target segment risk P95 for risk-adaptive learning"),
    ("risk_adaptive_epsilon", "0.02", "risk floor for stable multiplicative adaptation"),
    ("risk_adaptive_log_gain", "0.15", "nominal log-domain gain near the risk target"),
    ("risk_adaptive_low_risk_log_gain", "0.40", "maximum log-domain gain for low-risk segments"),
    ("risk_adaptive_low_risk_threshold", "0.20", "effective risk below which maximum gain applies"),
    ("risk_adaptive_tracking_trend_gate_m", "0.02", "freeze upward learning when local P95 error rises this much [m]"),
    ("risk_adaptive_min_samples", "8", "minimum risk observations per segment"),
    ("risk_adaptive_lateral_target_m", "0.24", "local P95 lateral target normalized into the risk-ratio update [m]"),
    ("risk_adaptive_use_warmup_lap", "false", "allow densely sampled completed lap 0 to seed risk-adaptive update"),
    ("risk_censored_log_step_mps", "6.9534", "CSRL additive speed gain per unit log-risk residual [m/s]"),
    ("risk_censored_down_log_step_mps", "6.9534", "CSRL downward log-risk gain; default matches the upward gain [m/s]"),
    ("risk_censored_warmup_log_gain", "0.0", "cap lap-0 positive CSRL updates using a multiplicative log gain; 0 disables"),
    ("risk_censored_preserve_downstep", "false", "retain valid negative CSRL update as a cap through smoothing before kinematic projection"),
    ("risk_censored_execution_weighting", "false", "weight only positive risk-censored updates by speed-command execution confidence"),
    ("risk_censored_execution_error_scale_mps", "3.0", "positive speed-error e-folding scale for execution confidence [m/s]"),
    ("incident_speed_ceiling_file", "", "optional incident-derived local upper envelope for learned speed memory [JSON]"),
    ("post_envelope_kinematic_projection", "false", "one-sided cyclic projection after speed ceilings; requires |Δv²| <= 2*a_max*ds"),
    ("initial_profile_curvature_accel_mps2", "0.0", "one-time curvature-feasible initial profile; 0 disables [m/s²]"),
    ("initial_profile_speed_cap_mps", "0.0", "initial-profile straight-speed ceiling; 0 uses initial_speed [m/s]"),
    ("alim_initial_mps2", "8.0", "ALIM baseline initial total acceleration envelope [m/s²]"),
    ("alim_min_mps2", "1.0", "ALIM baseline lower acceleration bound [m/s²]"),
    ("alim_max_mps2", "17.0", "ALIM baseline upper acceleration bound [m/s²]"),
    ("alim_a1", "4.5", "ALIM fuzzy RMS-error slope reconstructed from the paper's endpoint increments"),
    ("alim_a2", "0.2666666667", "ALIM fuzzy acceptable RMS error [m], reconstructed; tune/sweep separately"),
    ("alim_error_scale", "1.0", "Scale lateral-error inputs before the ALIM fuzzy update"),
    ("alim_buffer_s", "0.35", "ALIM feedback delay buffer [s]"),
    ("alim_steering_ratio", "15.015", "convert measured steering-wheel command to road-wheel angle for ALIM [ratio]"),
    ("alim_learning_start_lap", "2", "completed laps before activating ALIM ILC"),
    ("alim_min_samples", "8", "minimum delayed samples per ALIM segment"),
    ("alim_use_attribution_gate", "true", "apply project-specific attribution veto to ALIM fuzzy updates"),
    ("stability_guard_enabled", "false", "enable local beta/yaw speed governor"),
    ("stability_guard_risk_threshold", "0.18", "minimum normalized stability risk to trigger speed governor"),
    ("stability_guard_min_speed_mps", "15.0", "ignore stability warning below this speed [m/s]"),
    ("stability_guard_start_distance_m", "16.0", "begin cap this far ahead to avoid an abrupt target drop [m]"),
    ("stability_guard_horizon_m", "48.0", "distance ahead to cap after a stability warning [m]"),
    ("stability_guard_base_factor", "0.92", "speed factor at the first stability warning"),
    ("stability_guard_max_reduction", "0.20", "additional speed reduction as normalized stability risk rises"),
    ("lookahead_gain_s", "0.45", "Pure Pursuit speed-scaled lookahead gain [s]; expose for controller calibration"),
    ("downshift_rpm", "4000.0", "gearbox downshift threshold [rpm]; 4000 preserves existing follower default"),
    ("full_course_yellow_flag", "9", "PAIRSim /race_control track_flag enum for Full Course Yellow"),
    ("full_course_yellow_speed_mps", "10.0", "temporary v_cmd ceiling while live FCY is active"),
    ("brake_actuator_effectiveness", "1.0", "post-controller brake actuator effectiveness scale; 1.0 is nominal"),
    ("positive_accel_feedforward_gain", "0.0", "optional throttle feedforward per positive v_cmd slope; 0 disables it"),
    ("positive_accel_feedforward_cap_pct", "20.0", "maximum extra throttle effort from positive v_cmd slope [percentage points]"),
    ("run_dir", "", "where to snapshot v_mem each lap; empty disables"),
    ("learning", "true", "false runs the execution layer only"),
    # Keep both nodes on one GNSS source: a follower and a reference reading
    # different antennas disagree about where the car is by half a metre.
    ("gps_topic", "/novatel_bottom/fix", "GNSS position source"),
    ("imu_topic", "/novatel_bottom/imu/data", "body attitude source"),
    # Per-track overrides. Empty means "take it from the TRACKS table".
    ("path_file", "", "override the track's reference path CSV"),
    ("origin_lat", "", "override the track's ENU origin latitude [deg]"),
    ("origin_lon", "", "override the track's ENU origin longitude [deg]"),
    ("lateral_max", "", "override: lateral error at which r_tracking reaches 1 [m]"),
    ("offtrack_lateral", "", "override: lateral error counted as off-track [m]"),
]


def launch_setup(context, *args, **kwargs):
    name = LaunchConfiguration("track").perform(context).strip().lower()
    if name not in TRACKS:
        raise RuntimeError(
            f"unknown track {name!r}; known tracks: {', '.join(sorted(TRACKS))}"
        )
    spec = TRACKS[name]
    data_dir = os.path.join(get_package_share_directory("racing_reference"), "data")

    def override(arg, key, cast=float):
        raw = LaunchConfiguration(arg).perform(context).strip()
        return cast(raw) if raw else spec[key]

    path_file = LaunchConfiguration("path_file").perform(context).strip()
    path_file = path_file or os.path.join(data_dir, spec["path"])
    if not os.path.isfile(path_file):
        raise RuntimeError(f"reference path not found: {path_file}")

    origin_lat = override("origin_lat", "origin_lat")
    origin_lon = override("origin_lon", "origin_lon")
    lateral_max = override("lateral_max", "lateral_max")
    offtrack_lateral = override("offtrack_lateral", "offtrack_lateral")

    print(
        f"[learning.launch] track={name}  path={os.path.basename(path_file)}  "
        f"origin=({origin_lat}, {origin_lon})  "
        f"lateral_max={lateral_max}  offtrack={offtrack_lateral}"
    )

    geo = {
        "path_file": path_file,
        "origin_lat_deg": origin_lat,
        "origin_lon_deg": origin_lon,
        "gps_topic": LaunchConfiguration("gps_topic"),
        "imu_topic": LaunchConfiguration("imu_topic"),
    }
    initial_speed = LaunchConfiguration("initial_speed")
    v_max = LaunchConfiguration("v_max")
    v_min = LaunchConfiguration("v_min")

    execution_layer = [
        # Stub: publishes an unconstrained ceiling so racing_reference always has
        # a second input to min() and nothing special-cases a missing topic.
        Node(
            package="experiment_manager",
            executable="flag_constraint_node",
            output="screen",
            parameters=[{
                "full_course_yellow_value": LaunchConfiguration("full_course_yellow_flag"),
                "full_course_yellow_speed_mps": LaunchConfiguration("full_course_yellow_speed_mps"),
            }],
        ),
        Node(
            package="racing_reference",
            executable="reference_node",
            output="screen",
            parameters=[
                dict(
                    geo,
                    initial_speed_mps=initial_speed,
                    v_max_mps=v_max,
                    v_min_mps=v_min,
                    segment_length_m=LaunchConfiguration("segment_length"),
                    a_brake_mps2=LaunchConfiguration("reference_a_brake_mps2"),
                    curvature_window_m=LaunchConfiguration("reference_curvature_window_m"),
                )
            ],
        ),
        # Pure Pursuit needs the path geometry for steering -- /l2l/v_cmd carries
        # speed only -- so the follower loads the same CSV. Both nodes take it
        # from one track selection on purpose: a follower still on the packaged
        # LVMS track while racing_reference has switched circuits reports the
        # car as thousands of kilometres off its path.
        Node(
            package="lvms_control",
            executable="lvms_follower",
            output="screen",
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
                package="racing_measurement",
                executable="measurement_node",
                output="screen",
                parameters=[
                    {
                        "lateral_max_m": lateral_max,
                        "offtrack_lateral_m": offtrack_lateral,
                    }
                ],
            ),
            Node(package="state_machine", executable="attribution_node", output="screen"),
            Node(
                package="speed_optimizer",
                executable="optimizer_node",
                output="screen",
                parameters=[
                    {
                        "initial_speed_mps": initial_speed,
                        "v_max_mps": v_max,
                        "v_min_mps": v_min,
                        "eta_up": LaunchConfiguration("eta_up"),
                        "eta_down": LaunchConfiguration("eta_down"),
                        "update_rule": LaunchConfiguration("update_rule"),
                        "memory_policy": LaunchConfiguration("memory_policy"),
                        "history_length": LaunchConfiguration("history_length"),
                        "history_risk_trend_lambda": LaunchConfiguration("history_risk_trend_lambda"),
                        "history_speed_error_scale_mps": LaunchConfiguration("history_speed_error_scale_mps"),
                        "history_loc_drop_mps": LaunchConfiguration("history_loc_drop_mps"),
                        "history_max_step_up_mps": LaunchConfiguration("history_max_step_up_mps"),
                        "history_max_step_down_mps": LaunchConfiguration("history_max_step_down_mps"),
                        "tracking_p95_target_m": LaunchConfiguration("tracking_p95_target_m"),
                        "tracking_p95_limit_m": LaunchConfiguration("tracking_p95_limit_m"),
                        "tracking_min_eta_scale": LaunchConfiguration("tracking_min_eta_scale"),
                        "tracking_local_downshift_limit_m": LaunchConfiguration("tracking_local_downshift_limit_m"),
                        "tracking_local_downshift_mps": LaunchConfiguration("tracking_local_downshift_mps"),
                        "tracking_local_min_samples": LaunchConfiguration("tracking_local_min_samples"),
                        "risk_adaptive_target": LaunchConfiguration("risk_adaptive_target"),
                        "risk_adaptive_epsilon": LaunchConfiguration("risk_adaptive_epsilon"),
                        "risk_adaptive_log_gain": LaunchConfiguration("risk_adaptive_log_gain"),
                        "risk_adaptive_low_risk_log_gain": LaunchConfiguration("risk_adaptive_low_risk_log_gain"),
                        "risk_adaptive_low_risk_threshold": LaunchConfiguration("risk_adaptive_low_risk_threshold"),
                        "risk_adaptive_tracking_trend_gate_m": LaunchConfiguration("risk_adaptive_tracking_trend_gate_m"),
                        "risk_adaptive_min_samples": LaunchConfiguration("risk_adaptive_min_samples"),
                        "risk_adaptive_lateral_target_m": LaunchConfiguration("risk_adaptive_lateral_target_m"),
                        "risk_adaptive_use_warmup_lap": LaunchConfiguration("risk_adaptive_use_warmup_lap"),
                        "risk_censored_log_step_mps": LaunchConfiguration("risk_censored_log_step_mps"),
                        "risk_censored_down_log_step_mps": LaunchConfiguration("risk_censored_down_log_step_mps"),
                        "risk_censored_warmup_log_gain": LaunchConfiguration("risk_censored_warmup_log_gain"),
                        "risk_censored_preserve_downstep": LaunchConfiguration("risk_censored_preserve_downstep"),
                        "risk_censored_execution_weighting": LaunchConfiguration("risk_censored_execution_weighting"),
                        "risk_censored_execution_error_scale_mps": LaunchConfiguration("risk_censored_execution_error_scale_mps"),
                        "incident_speed_ceiling_file": LaunchConfiguration("incident_speed_ceiling_file"),
                        "post_envelope_kinematic_projection": LaunchConfiguration("post_envelope_kinematic_projection"),
                        "track_name": LaunchConfiguration("track"),
                        "initial_profile_curvature_accel_mps2": LaunchConfiguration("initial_profile_curvature_accel_mps2"),
                        "initial_profile_speed_cap_mps": LaunchConfiguration("initial_profile_speed_cap_mps"),
                        "alim_initial_mps2": LaunchConfiguration("alim_initial_mps2"),
                        "alim_min_mps2": LaunchConfiguration("alim_min_mps2"),
                        "alim_max_mps2": LaunchConfiguration("alim_max_mps2"),
                        "alim_a1": LaunchConfiguration("alim_a1"),
                        "alim_a2": LaunchConfiguration("alim_a2"),
                        "alim_error_scale": LaunchConfiguration("alim_error_scale"),
                        "alim_buffer_s": LaunchConfiguration("alim_buffer_s"),
                        "alim_steering_ratio": LaunchConfiguration("alim_steering_ratio"),
                        "alim_learning_start_lap": LaunchConfiguration("alim_learning_start_lap"),
                        "alim_min_samples": LaunchConfiguration("alim_min_samples"),
                        "alim_use_attribution_gate": LaunchConfiguration("alim_use_attribution_gate"),
                        "stability_guard_enabled": LaunchConfiguration("stability_guard_enabled"),
                        "stability_guard_risk_threshold": LaunchConfiguration("stability_guard_risk_threshold"),
                        "stability_guard_min_speed_mps": LaunchConfiguration("stability_guard_min_speed_mps"),
                        "stability_guard_start_distance_m": LaunchConfiguration("stability_guard_start_distance_m"),
                        "stability_guard_horizon_m": LaunchConfiguration("stability_guard_horizon_m"),
                        "stability_guard_base_factor": LaunchConfiguration("stability_guard_base_factor"),
                        "stability_guard_max_reduction": LaunchConfiguration("stability_guard_max_reduction"),
                        "run_dir": LaunchConfiguration("run_dir"),
                    }
                ],
            ),
        ],
    )

    return execution_layer + [learning_layer]


def generate_launch_description():
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description in ARGUMENTS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=launch_setup)])
