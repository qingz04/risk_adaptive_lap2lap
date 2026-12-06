#!/usr/bin/env python3
"""Pause a live Monza run on off-track lateral error and log early warnings."""
import argparse
import json
import os
import signal
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from l2l_msgs.msg import LapSummary, RiskReport, SpeedProfile, TrackPosition


class Guard(Node):
    def __init__(self, args):
        super().__init__("monza_lateral_safety_guard")
        self.args = args
        self.path = Path(args.out)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.log_file = self.path.open("a", encoding="utf-8")
        self.triggered = False
        self.valid_laps = 0
        self.started_wall = time.monotonic()
        self.last_position_wall = None
        self.latest_speed_mps = None
        self.stability_hold_active = False
        self.create_subscription(TrackPosition, "/l2l/track_position", self.on_position, 100)
        self.create_subscription(RiskReport, "/l2l/risk", self.on_risk, 100)
        self.create_subscription(SpeedProfile, "/l2l/speed_profile_update", self.on_profile, 10)
        self.create_subscription(LapSummary, "/l2l/lap_summary", self.on_lap_summary, 10)
        self.create_timer(1.0, self.check_stale)
        self.record({"event": "monitor_ready", "threshold_m": self.args.threshold,
                     "warning_m": self.args.warning,
                     "max_valid_laps": self.args.stop_after_valid_laps,
                     "profile_cap_stop_enabled": not self.args.ignore_profile_cap,
                     "startup_grace_s": self.args.startup_grace,
                     "max_lap_p95_m": self.args.max_valid_lap_p95_lateral})

    def record(self, row):
        row["time_utc"] = datetime.now(timezone.utc).isoformat()
        self.log_file.write(json.dumps(row) + "\n")
        self.log_file.flush()

    def on_position(self, msg):
        self.last_position_wall = time.monotonic()
        self.latest_speed_mps = float(msg.speed)
        lateral = abs(float(msg.lateral_m))
        if lateral >= self.args.warning:
            self.record({"event": "lateral_warning", "lap": int(msg.lap),
                         "s_m": float(msg.s), "segment": int(msg.segment),
                         "abs_lateral_m": lateral, "speed_mps": float(msg.speed)})
        if lateral <= self.args.threshold or self.triggered:
            return
        self.stop_run({"event": "safety_pause", "lap": int(msg.lap),
                       "s_m": float(msg.s), "segment": int(msg.segment),
                       "abs_lateral_m": lateral, "speed_mps": float(msg.speed),
                       "threshold_m": self.args.threshold})

    def on_profile(self, msg):
        if self.triggered or self.args.ignore_profile_cap or not msg.v_mem:
            return
        peak = max(float(value) for value in msg.v_mem)
        if peak < self.args.v_max - self.args.cap_tolerance:
            return
        self.stop_run({"event": "profile_cap_binding", "lap": int(msg.lap),
                       "profile_max_mps": peak, "v_max_mps": self.args.v_max,
                       "tolerance_mps": self.args.cap_tolerance})

    def on_risk(self, msg):
        threshold = self.args.stability_risk_stop_threshold
        if self.triggered or threshold <= 0.0:
            return
        stability = float(msg.r_stability)
        feasibility = float(msg.r_feasibility)
        if stability < threshold:
            self.stability_hold_active = False
            return
        # Slip angle is poorly conditioned as the car pulls away from rest.
        # Keep the independent lateral-distance stop active at all speeds, but
        # do not treat a low-speed beta transient as a sustained stability loss.
        speed = self.latest_speed_mps
        if speed is not None and speed < self.args.stability_min_speed_mps:
            if not self.stability_hold_active:
                self.record({"event": "stability_risk_held_below_speed_gate",
                             "s_m": float(msg.s), "segment": int(msg.segment),
                             "r_stability": stability, "r_feasibility": feasibility,
                             "beta": float(msg.beta), "yaw_rate_radps": float(msg.yaw_rate),
                             "speed_mps": speed,
                             "stability_min_speed_mps": self.args.stability_min_speed_mps})
            self.stability_hold_active = True
            return
        self.stability_hold_active = False
        self.stop_run({"event": "stability_or_feasibility_risk_stop",
                       "s_m": float(msg.s), "segment": int(msg.segment),
                       "r_stability": stability, "r_feasibility": feasibility,
                       "threshold": threshold, "beta": float(msg.beta),
                       "yaw_rate_radps": float(msg.yaw_rate),
                       "speed_mps": speed,
                       "stability_min_speed_mps": self.args.stability_min_speed_mps})

    def on_lap_summary(self, msg):
        if self.triggered or not msg.valid:
            return
        self.valid_laps += 1
        self.record({"event": "valid_lap_complete", "lap": int(msg.lap),
                     "valid_laps_observed": self.valid_laps,
                     "lap_time_s": float(msg.lap_time_s),
                     "p95_abs_lateral_m": float(msg.p95_abs_lateral_m),
                     "offtrack_events": int(msg.offtrack_events)})
        if (
            self.args.max_valid_lap_p95_lateral > 0.0
            and float(msg.p95_abs_lateral_m) > self.args.max_valid_lap_p95_lateral
        ):
            self.stop_run({"event": "lap_tracking_quality_stop", "lap": int(msg.lap),
                           "p95_abs_lateral_m": float(msg.p95_abs_lateral_m),
                           "max_valid_lap_p95_lateral_m": self.args.max_valid_lap_p95_lateral})
            return
        if self.args.stop_after_valid_laps > 0 and self.valid_laps >= self.args.stop_after_valid_laps:
            self.stop_run({"event": "planned_endpoint", "lap": int(msg.lap),
                           "valid_laps_completed": self.valid_laps,
                           "stop_after_valid_laps": self.args.stop_after_valid_laps})

    def check_stale(self):
        if self.triggered:
            return
        now = time.monotonic()
        if self.last_position_wall is None:
            if now - self.started_wall <= self.args.startup_grace:
                return
            self.stop_run({"event": "initial_telemetry_timeout",
                           "seconds_without_track_position": round(now - self.started_wall, 2),
                           "startup_grace_s": self.args.startup_grace})
            return
        last = self.last_position_wall
        if now - last <= self.args.telemetry_timeout:
            return
        self.stop_run({"event": "telemetry_timeout",
                       "seconds_without_track_position": round(now - last, 2),
                       "timeout_s": self.args.telemetry_timeout})

    def stop_run(self, row):
        if self.triggered:
            return
        self.triggered = True
        self.record(row)
        active = subprocess.run(["xdotool", "getactivewindow"], capture_output=True,
                                text=True, check=False).stdout.strip()
        if active != str(self.args.window):
            subprocess.run(["xdotool", "windowactivate", "--sync", str(self.args.window)], check=False)
            time.sleep(0.5)
        subprocess.run(["xdotool", "mousemove", "--sync", "--window", str(self.args.window), "92", "33"], check=False)
        time.sleep(0.75)
        subprocess.run(["xdotool", "click", "1"], check=False)
        time.sleep(0.75)
        # Save what is actually visible to the operator. The Unity/OpenGL
        # backing image can lag a pause transition for several rendered frames.
        shot = self.path.parent / "setup" / "safety_pause_root.png"
        subprocess.run(["import", "-window", "root", str(shot)],
                       check=False, timeout=5, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)
        # The live runner starts ros2 launch under `setsid`, separate from its
        # shell wrapper. Signalling only the wrapper can leave every ROS node
        # alive after PAIRSim pauses. The monitor is passed the launch PID; when
        # it is the process-group leader, stop that isolated stack as a unit so
        # the wrapper's EXIT trap can close the recorder and export the bag.
        for pid in (self.args.runner_pid, self.args.topic_logger_pid):
            if pid <= 0:
                continue
            try:
                pgid = os.getpgid(pid)
                if pgid == pid:
                    os.killpg(pgid, signal.SIGINT)
                else:
                    os.kill(pid, signal.SIGINT)
            except (ProcessLookupError, PermissionError):
                pass
        self.get_logger().error(f"SAFETY/TELEMETRY STOP: {row}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--window", type=int, required=True)
    parser.add_argument("--runner-pid", type=int, required=True)
    parser.add_argument("--topic-logger-pid", type=int, default=0,
                        help="optional isolated topic-rate logger process/group to stop at run end")
    parser.add_argument("--threshold", type=float, default=6.0)
    parser.add_argument("--warning", type=float, default=4.0)
    parser.add_argument("--telemetry-timeout", type=float, default=12.0)
    parser.add_argument("--startup-grace", type=float, default=90.0,
                        help="allow setup/green-start time for the first TrackPosition sample")
    parser.add_argument("--v-max", type=float, default=75.0)
    parser.add_argument("--cap-tolerance", type=float, default=0.05)
    parser.add_argument("--ignore-profile-cap", action="store_true",
                        help="do not pause when the planner profile reaches v_max")
    parser.add_argument("--max-valid-lap-p95-lateral", type=float, default=0.0,
                        help="stop after a completed valid lap whose P95 lateral error exceeds this value; 0 disables")
    parser.add_argument("--stability-risk-stop-threshold", type=float, default=0.0,
                        help="pause when r_stability reaches this value above the stability speed gate; 0 disables")
    parser.add_argument("--stability-min-speed-mps", type=float, default=5.0,
                        help="minimum speed for the r_stability tripwire; lateral stop remains active at all speeds")
    parser.add_argument("--stop-after-valid-laps", type=int, default=0)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Guard(args)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.triggered:
            executor.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if not node.triggered:
            node.record({"event": "monitor_exception", "error": repr(exc)})
            node.stop_run({"event": "monitor_exception_pause", "error": repr(exc)})
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        executor.shutdown()
        node.log_file.close()
        node.destroy_node()


if __name__ == "__main__":
    main()
