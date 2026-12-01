#!/usr/bin/env python3
"""A synthetic vehicle with a known speed limit, for validating the learner.

The simulator tells you whether the code runs. It does not tell you whether the
learner converged to the *right* profile, because the true limit is unknown
there. Here the limit is constructed, so learned memory can be compared against
ground truth.

The plant is deliberately crude but has the one property that matters: a real,
location-dependent speed ceiling that produces rising risk as it is approached.

    v_limit(s) = sqrt(a_lat_max / curvature(s))      capped to [v_floor, v_ceiling]
    lateral error ~ lateral_max * (v / v_limit)^2

At ``v = v_limit`` the lateral error reaches ``lateral_max``, so ``r_tracking``
reaches 1 and the update step changes sign. A correct learner must converge to
``v_limit(s)`` and stop there.

    python3 fake_plant.py --time-scale 10 --laps 15
"""

import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float32

from autonoma_msgs.msg import PowertrainData, VehicleData

sys.path.insert(0, "/home/qingz/Desktop/lap2lap/workspace/src/racing_reference")
from racing_reference.track import Track  # noqa: E402

R = 6378137.0
LAT0 = 36.274499
LON0 = -115.012626
TRACK_CSV = (
    "/home/qingz/Desktop/lap2lap/workspace/src/racing_reference/data/lvms_track.csv"
)


def enu_to_geodetic(x, y):
    return (
        LAT0 + math.degrees(y / R),
        LON0 + math.degrees(x / (R * math.cos(math.radians(LAT0)))),
    )


class FakePlant(Node):
    def __init__(self, args):
        super().__init__("fake_plant")
        self.track = Track.from_csv(TRACK_CSV)
        self.scale = args.time_scale
        self.lateral_max = args.lateral_max
        self.accel = args.accel

        self.v_limit = self.build_limit(args.a_lat, args.v_floor, args.v_ceiling)
        self.s = 0.0
        self.v = 0.0
        self.v_cmd = args.initial_speed

        self.fix = self.create_publisher(NavSatFix, "/novatel_bottom/fix", 10)
        self.imu = self.create_publisher(Imu, "/novatel_bottom/imu/data", 10)
        self.twist = self.create_publisher(
            TwistWithCovarianceStamped, "/COM/ins_twist", 10
        )
        self.vdata = self.create_publisher(VehicleData, "/vehicle_data", 10)
        self.pdata = self.create_publisher(PowertrainData, "/powertrain_data", 10)
        self.create_subscription(Float32, "/l2l/v_cmd", self.on_v_cmd, 10)

        self.dt = 0.01
        self.create_timer(self.dt, self.step)

        lo, hi = min(self.v_limit), max(self.v_limit)
        self.get_logger().info(
            f"plant ready: true v_limit spans {lo:.1f}-{hi:.1f} m/s "
            f"over {len(self.v_limit)} points, time scale x{self.scale}"
        )

    def build_limit(self, a_lat, floor, ceiling):
        """Cornering-limited speed from the path's own curvature."""
        n = self.track.n
        limit = []
        for i in range(n):
            a = self.track.xy[(i - 1) % n]
            b = self.track.xy[i]
            c = self.track.xy[(i + 1) % n]
            # Menger curvature of the three points.
            area = abs(
                (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
            ) / 2.0
            d = math.dist(a, b) * math.dist(b, c) * math.dist(a, c)
            kappa = 0.0 if d < 1e-9 else 4.0 * area / d
            v = ceiling if kappa < 1e-6 else math.sqrt(a_lat / kappa)
            limit.append(max(floor, min(ceiling, v)))
        # Smooth so the limit does not jump between adjacent samples.
        for _ in range(20):
            limit = [
                0.25 * limit[(i - 1) % n] + 0.5 * limit[i] + 0.25 * limit[(i + 1) % n]
                for i in range(n)
            ]
        return limit

    def on_v_cmd(self, msg):
        if math.isfinite(msg.data):
            self.v_cmd = float(msg.data)

    def limit_at(self, s):
        return self.v_limit[int(s / self.track.spacing) % self.track.n]

    def step(self):
        dt = self.dt * self.scale

        # First-order speed tracking, so the car cannot teleport to v_cmd.
        error = self.v_cmd - self.v
        self.v += max(-self.accel * dt, min(self.accel * dt, error))
        self.v = max(0.0, self.v)
        self.s = (self.s + self.v * dt) % self.track.length

        limit = self.limit_at(self.s)
        # The ground truth the learner has to find: error grows quadratically
        # and reaches lateral_max exactly at the limit.
        lateral = self.lateral_max * (self.v / limit) ** 2

        x, y = self.track.point_at(self.s)
        heading = self.track.heading_at(self.s)
        x -= lateral * math.sin(heading)
        y += lateral * math.cos(heading)
        lat, lon = enu_to_geodetic(x, y)
        now = self.get_clock().now().to_msg()

        f = NavSatFix()
        f.header.stamp = now
        f.latitude, f.longitude = lat, lon
        self.fix.publish(f)

        i = Imu()
        i.header.stamp = now
        i.orientation.z = math.sin(heading / 2.0)
        i.orientation.w = math.cos(heading / 2.0)
        self.imu.publish(i)

        t = TwistWithCovarianceStamped()
        t.header.stamp = now
        t.twist.twist.linear.x = self.v
        t.twist.twist.linear.y = 0.3 * lateral  # small sideslip proxy
        self.twist.publish(t)

        vd = VehicleData()
        vd.header.stamp = now
        vd.sys_state = 9  # DRIVING
        vd.steering_wheel_angle = float(30.0 * (12.0 / max(limit, 1.0)))
        vd.front_brake_pressure = 0.0
        self.vdata.publish(vd)

        pd = PowertrainData()
        pd.header.stamp = now
        pd.engine_rpm = 5000.0
        pd.current_gear = 4
        # Saturate only when asked for far more than the plant can deliver.
        pd.throttle_position = 100.0 if error > 2.0 else 40.0
        pd.vehicle_speed_kmph = self.v * 3.6
        self.pdata.publish(pd)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--time-scale", type=float, default=10.0)
    p.add_argument("--initial-speed", type=float, default=10.0)
    p.add_argument("--a-lat", type=float, default=12.0, help="lateral accel limit [m/s^2]")
    p.add_argument("--v-floor", type=float, default=18.0)
    p.add_argument("--v-ceiling", type=float, default=45.0)
    p.add_argument("--lateral-max", type=float, default=2.0)
    p.add_argument("--accel", type=float, default=6.0)
    p.add_argument("--laps", type=int, default=0, help="unused; stop with Ctrl+C")
    args = p.parse_args()

    rclpy.init()
    node = FakePlant(args)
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
