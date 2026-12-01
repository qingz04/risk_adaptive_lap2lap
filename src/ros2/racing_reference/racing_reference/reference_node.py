"""Publishes where the car is on the track and what speed it should be holding.

Owns the only authoritative answer to "where on the track am I", and combines
long-term memory with any temporary ceiling:

    v_cmd(s) = min( v_mem(s), v_env(s) )

Before any learning exists, ``v_mem`` is flat at ``initial_speed_mps``, so the
car runs the constant-speed baseline and nothing downstream has to special-case
an empty memory.
"""

import math

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float32

from autonoma_msgs.msg import RaceControl
from l2l_msgs.msg import EnvConstraint, SpeedProfile, TrackPosition

from .geodesy import geodetic_to_enu, quaternion_to_yaw, wrap_angle
from .track import Track

# Large finite value rather than inf: it survives float32 serialisation and
# min() cleanly, and shows up as an obvious sentinel in logs.
V_UNCONSTRAINED = 1.0e4


class ReferenceNode(Node):
    def __init__(self):
        super().__init__("racing_reference")

        self.declare_parameter("path_file", "")
        self.declare_parameter("segment_length_m", 8.0)
        self.declare_parameter("resample_spacing_m", 2.0)
        self.declare_parameter("curvature_window_m", 8.0)
        self.declare_parameter("initial_speed_mps", 10.0)
        self.declare_parameter("v_min_mps", 5.0)
        self.declare_parameter("v_max_mps", 75.0)
        self.declare_parameter("publish_rate_hz", 100.0)
        self.declare_parameter("nearest_search_window", 60)
        self.declare_parameter("telemetry_timeout_s", 1.0)

        # Braking preview. Without it v_cmd is a step: memory for the current
        # segment, then a sudden drop on entering a slower one. A PID only
        # reacts once that error exists, so the car arrives at a corner at full
        # straight-line speed and has to brake hard mid-corner, which is how it
        # spins. The envelope below turns that step into a ramp that starts
        # early enough to brake at a_brake.
        self.declare_parameter("preview_distance_m", 150.0)
        self.declare_parameter("a_brake_mps2", 6.0)

        self.declare_parameter("origin_lat_deg", 36.274499)
        self.declare_parameter("origin_lon_deg", -115.012626)
        self.declare_parameter("gps_topic", "/novatel_bottom/fix")
        self.declare_parameter("imu_topic", "/novatel_bottom/imu/data")
        self.declare_parameter("twist_topic", "/COM/ins_twist")

        # Read once into members. Calling get_parameter() inside a 100 Hz loop
        # is a measurable cost in rclpy and buys nothing here.
        self.origin_lat = float(self.get_parameter("origin_lat_deg").value)
        self.origin_lon = float(self.get_parameter("origin_lon_deg").value)
        self.initial_speed = float(self.get_parameter("initial_speed_mps").value)
        self.v_min = float(self.get_parameter("v_min_mps").value)
        self.v_max = float(self.get_parameter("v_max_mps").value)
        self.search_window = int(self.get_parameter("nearest_search_window").value)
        self.timeout_s = float(self.get_parameter("telemetry_timeout_s").value)
        self.curvature_window_m = float(self.get_parameter("curvature_window_m").value)
        self.preview_m = float(self.get_parameter("preview_distance_m").value)
        self.a_brake = float(self.get_parameter("a_brake_mps2").value)

        path_file = str(self.get_parameter("path_file").value)
        if not path_file:
            path_file = (
                get_package_share_directory("racing_reference")
                + "/data/lvms_track.csv"
            )

        self.track = Track.from_csv(
            path_file,
            segment_length_m=float(self.get_parameter("segment_length_m").value),
            resample_spacing_m=float(self.get_parameter("resample_spacing_m").value),
        )

        # Flat memory until speed_optimizer says otherwise.
        self.v_mem = [self.initial_speed] * self.track.n_segments

        self.position = None
        self.yaw = None
        self.speed = 0.0
        self.last_state_time = None

        self.v_env = V_UNCONSTRAINED
        self.hint = None
        self.prev_s = None
        self.lap = 0
        self.crossed_once = False

        self.race_lap_count = None
        self.race_lap_distance = None
        self.last_lap_log = -1

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.create_subscription(
            NavSatFix, self.get_parameter("gps_topic").value, self.on_fix, 10
        )
        self.create_subscription(
            Imu, self.get_parameter("imu_topic").value, self.on_imu, 10
        )
        self.create_subscription(
            TwistWithCovarianceStamped,
            self.get_parameter("twist_topic").value,
            self.on_twist,
            10,
        )
        self.create_subscription(RaceControl, "/race_control", self.on_race_control, 10)
        self.create_subscription(
            SpeedProfile, "/l2l/speed_profile_update", self.on_profile_update, latched
        )
        self.create_subscription(
            EnvConstraint, "/l2l/env_constraint", self.on_env_constraint, 10
        )

        self.pub_position = self.create_publisher(TrackPosition, "/l2l/track_position", 10)
        self.pub_v_cmd = self.create_publisher(Float32, "/l2l/v_cmd", 10)
        self.pub_profile = self.create_publisher(SpeedProfile, "/l2l/speed_profile", latched)

        rate = float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(1.0 / rate, self.update)

        self.get_logger().info(
            f"track: {self.track.length:.1f} m, {self.track.n} polyline points at "
            f"{self.track.spacing:.2f} m, {self.track.n_segments} segments at "
            f"{self.track.segment_length:.2f} m"
        )
        self.publish_profile()

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------

    def on_fix(self, msg):
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        self.position = geodetic_to_enu(
            msg.latitude, msg.longitude, self.origin_lat, self.origin_lon
        )
        self.last_state_time = self.get_clock().now()

    def on_imu(self, msg):
        q = msg.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        if yaw is not None:
            self.yaw = yaw

    def on_twist(self, msg):
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def on_race_control(self, msg):
        self.race_lap_count = int(msg.lap_count)
        self.race_lap_distance = float(msg.lap_distance)

    def on_env_constraint(self, msg):
        self.v_env = (
            float(msg.v_env) if math.isfinite(msg.v_env) else V_UNCONSTRAINED
        )

    def on_profile_update(self, msg):
        if len(msg.v_mem) != self.track.n_segments:
            self.get_logger().error(
                f"ignoring profile update with {len(msg.v_mem)} segments, "
                f"expected {self.track.n_segments}"
            )
            return
        self.v_mem = [
            min(max(float(v), self.v_min), self.v_max) for v in msg.v_mem
        ]
        self.publish_profile()

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    def update(self):
        if self.position is None or self.yaw is None:
            return

        stale = (
            self.last_state_time is None
            or (self.get_clock().now() - self.last_state_time).nanoseconds * 1e-9
            > self.timeout_s
        )

        x, y = self.position
        s, lateral, path_heading, index = self.track.project(
            x, y, self.hint, self.search_window
        )
        self.hint = index

        self.update_lap(s)

        segment = self.track.segment_of(s)
        v_mem_now = self.v_mem[segment]
        v_cmd_now = min(self.preview_limited_speed(s, segment), self.v_env)

        msg = TrackPosition()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.s = float(s)
        msg.segment = int(segment)
        msg.lateral_m = float(lateral)
        msg.heading_error = float(wrap_angle(self.yaw - path_heading))
        msg.edge_margin_m = float("nan")  # needs a boundary definition; not yet available
        msg.speed = float(self.speed)
        msg.lap = int(self.lap)
        msg.lap_valid = bool(self.crossed_once and not stale)
        msg.track_length = float(self.track.length)
        msg.v_mem_now = float(v_mem_now)
        msg.v_cmd_now = float(v_cmd_now)
        self.pub_position.publish(msg)

        if not stale:
            self.pub_v_cmd.publish(Float32(data=float(v_cmd_now)))

    def preview_limited_speed(self, s, segment):
        """Fastest the car may go now and still brake for everything ahead.

        For each upcoming segment, the speed from which ``a_brake`` is enough to
        reach that segment's memory by the time the car arrives:

            reachable = sqrt( v_mem(j)^2 + 2 * a_brake * distance_to_j )

        The command is the lowest of those. Far from a slow segment the term is
        large and memory governs; approaching one it falls continuously, so the
        controller sees a ramp instead of a cliff and starts braking on the
        straight rather than in the corner.

        This is the standard backward pass of velocity planning, evaluated at
        the car's actual position rather than on a fixed grid, so it stays
        smooth as the car moves within a segment.
        """
        best = self.v_mem[segment]
        n_ahead = int(self.preview_m / self.track.segment_length) + 1
        for k in range(1, n_ahead + 1):
            j = (segment + k) % self.track.n_segments
            distance = self.track.wrap_delta(s, self.track.s_of_segment_start(j))
            if distance > self.preview_m:
                break
            reachable = math.sqrt(
                self.v_mem[j] ** 2 + 2.0 * self.a_brake * distance
            )
            if reachable < best:
                best = reachable
        return best

    def update_lap(self, s):
        """Detect start/finish crossings from arc length.

        Deliberately independent of ``/race_control``: several PAIRSim telemetry
        fields are fixed placeholders, so lap counting cannot depend on one
        until it has been shown to move. Both are logged once per lap below so
        the question answers itself on the first run.
        """
        if self.prev_s is not None:
            three_quarters = 0.75 * self.track.length
            one_quarter = 0.25 * self.track.length
            if self.prev_s > three_quarters and s < one_quarter:
                self.lap += 1
                self.crossed_once = True
                self.log_lap()
        self.prev_s = s

    def log_lap(self):
        if self.lap == self.last_lap_log:
            return
        self.last_lap_log = self.lap
        self.get_logger().info(
            f"lap {self.lap} started | /race_control lap_count="
            f"{self.race_lap_count} lap_distance={self.race_lap_distance}"
        )

    def publish_profile(self):
        msg = SpeedProfile()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.lap = int(self.lap)
        msg.segment_length_m = float(self.track.segment_length)
        msg.track_length = float(self.track.length)
        msg.v_mem = [float(v) for v in self.v_mem]
        msg.v_cmd = [float(min(v, self.v_env)) for v in self.v_mem]
        msg.curvature = [
            float(abs(self.track.curvature_at(
                (i + 0.5) * self.track.segment_length,
                self.curvature_window_m,
            )))
            for i in range(self.track.n_segments)
        ]
        self.pub_profile.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ReferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
