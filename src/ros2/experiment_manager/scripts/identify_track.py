#!/usr/bin/env python3
"""Name the loaded track from one GPS fix.

The ``SelectedTrack`` integer mapping is undocumented. Each circuit sits at a
different real-world location, so a single ``/novatel_bottom/fix`` message
identifies which one loaded -- far cheaper than reading the enum out of the
Unity assembly.

    ros2 run ... or simply:  python3 identify_track.py
"""

import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

# Approximate circuit locations. Only used to pick the nearest match, so
# degree-level accuracy is plenty.
TRACKS = {
    "LVMS (Las Vegas Motor Speedway)": (36.2745, -115.0126),
    "IMS (Indianapolis Motor Speedway)": (39.7950, -86.2347),
    "Monza": (45.6156, 9.2811),
    "Kentucky Speedway": (38.7110, -84.9190),
}


class Identify(Node):
    def __init__(self):
        super().__init__("identify_track")
        self.create_subscription(NavSatFix, "/novatel_bottom/fix", self.on_fix, 10)
        self.get_logger().info("waiting for /novatel_bottom/fix ...")

    def on_fix(self, msg):
        lat, lon = msg.latitude, msg.longitude
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return

        best, best_km = None, None
        for name, (tlat, tlon) in TRACKS.items():
            dx = (lon - tlon) * 111.0 * math.cos(math.radians(lat))
            dy = (lat - tlat) * 111.0
            km = math.hypot(dx, dy)
            if best_km is None or km < best_km:
                best, best_km = name, km

        print(f"\nfix: lat={lat:.6f} lon={lon:.6f}")
        if best_km < 25.0:
            print(f"track: {best}   ({best_km:.1f} km from reference)")
            if best.startswith("LVMS"):
                print("-> this is the one lap2lap expects. SelectedTrack is correct.")
            else:
                print("-> not LVMS. Re-run make_scenario.py with a different --track.")
        else:
            print(f"track: unrecognised (nearest {best} at {best_km:.0f} km)")
        rclpy.shutdown()
        sys.exit(0)


def main():
    rclpy.init()
    node = Identify()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
