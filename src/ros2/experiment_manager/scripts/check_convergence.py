#!/usr/bin/env python3
"""Compare learned v_mem against the synthetic plant's true speed limit.

Only meaningful against ``fake_plant.py``, where the limit is constructed and
therefore known. In the simulator the true limit is unknown -- that is the whole
reason the method is model-free -- so this check cannot be run there.

What it answers: did the learner find the *shape* of the limit, not just move.
"""

import math
import time
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from l2l_msgs.msg import SpeedProfile

sys.path.insert(0, "/home/qingz/Desktop/lap2lap/workspace/src/racing_reference")
from racing_reference.track import Track  # noqa: E402

TRACK_CSV = (
    "/home/qingz/Desktop/lap2lap/workspace/src/racing_reference/data/lvms_track.csv"
)
A_LAT, V_FLOOR, V_CEILING = 12.0, 18.0, 45.0


def true_limit_per_segment(track):
    n = track.n
    limit = []
    for i in range(n):
        a, b, c = track.xy[(i - 1) % n], track.xy[i], track.xy[(i + 1) % n]
        area = abs((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])) / 2.0
        d = math.dist(a, b) * math.dist(b, c) * math.dist(a, c)
        kappa = 0.0 if d < 1e-9 else 4.0 * area / d
        v = V_CEILING if kappa < 1e-6 else math.sqrt(A_LAT / kappa)
        limit.append(max(V_FLOOR, min(V_CEILING, v)))
    for _ in range(20):
        limit = [
            0.25 * limit[(i - 1) % n] + 0.5 * limit[i] + 0.25 * limit[(i + 1) % n]
            for i in range(n)
        ]
    # Collapse to segment resolution the same way the learner sees the track.
    per_segment = [[] for _ in range(track.n_segments)]
    for i, v in enumerate(limit):
        per_segment[track.segment_of(i * track.spacing)].append(v)
    return [sum(v) / len(v) for v in per_segment]


class Checker(Node):
    def __init__(self):
        super().__init__("check_convergence")
        self.track = Track.from_csv(TRACK_CSV)
        self.truth = true_limit_per_segment(self.track)
        self.done = False
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(SpeedProfile, "/l2l/speed_profile", self.on_profile, latched)

    def on_profile(self, msg):
        learned = list(msg.v_mem)
        if len(learned) != len(self.truth):
            return
        self.done = True
        errors = [a - b for a, b in zip(learned, self.truth)]
        mae = sum(abs(e) for e in errors) / len(errors)
        bias = sum(errors) / len(errors)

        mean_l = sum(learned) / len(learned)
        mean_t = sum(self.truth) / len(self.truth)
        cov = sum(
            (a - mean_l) * (b - mean_t) for a, b in zip(learned, self.truth)
        )
        var_l = math.sqrt(sum((a - mean_l) ** 2 for a in learned))
        var_t = math.sqrt(sum((b - mean_t) ** 2 for b in self.truth))
        corr = cov / (var_l * var_t) if var_l > 1e-9 and var_t > 1e-9 else 0.0

        print(f"\nlap {msg.lap}, {len(learned)} segments")
        print(f"  learned v_mem : {min(learned):.1f} - {max(learned):.1f} m/s, mean {mean_l:.2f}")
        print(f"  true limit    : {min(self.truth):.1f} - {max(self.truth):.1f} m/s, mean {mean_t:.2f}")
        print(f"  MAE           : {mae:.2f} m/s")
        print(f"  bias          : {bias:+.2f} m/s  (negative = still exploring upward)")
        print(f"  shape corr    : {corr:+.3f}  (1.0 = found the spatial structure)")
        sys.stdout.flush()


def main():
    rclpy.init()
    node = Checker()
    try:
        # Spin until the latched profile arrives rather than exiting from inside
        # a callback, which rclpy swallows.
        deadline = time.time() + 20.0
        while rclpy.ok() and not node.done and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.done:
            print("no /l2l/speed_profile received within 20 s")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
