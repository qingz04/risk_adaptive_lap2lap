"""Map PAIRSim's live GUI Full Course Yellow flag to a temporary speed cap.

This node consumes the simulator-published /race_control topic. It does not
publish or fake race-control flags; an operator or preregistered GUI action must
set the actual PAIRSim track flag. The cap is a shared environment constraint,
so it lowers v_cmd while leaving learned v_mem untouched.
"""
import rclpy
from autonoma_msgs.msg import RaceControl
from l2l_msgs.msg import EnvConstraint, TrackPosition
from rclpy.node import Node

V_UNCONSTRAINED = 1.0e4


class FlagConstraintNode(Node):
    def __init__(self):
        super().__init__("flag_constraint")
        self.declare_parameter("full_course_yellow_value", 9)
        self.declare_parameter("full_course_yellow_speed_mps", 10.0)
        self.declare_parameter("publish_rate_hz", 100.0)
        self.fcy_value = int(self.get_parameter("full_course_yellow_value").value)
        self.fcy_speed = float(self.get_parameter("full_course_yellow_speed_mps").value)
        self.latest_track_flag = None
        self.active = False
        self.current_v_mem = None
        self.pub = self.create_publisher(EnvConstraint, "/l2l/env_constraint", 10)
        self.create_subscription(RaceControl, "/race_control", self.on_race_control, 10)
        self.create_subscription(TrackPosition, "/l2l/track_position", self.on_position, 10)
        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.create_timer(1.0 / rate, self.publish)
        self.get_logger().info(
            f"watching live /race_control; FCY flag={self.fcy_value}, "
            f"temporary cap={self.fcy_speed:.1f} m/s"
        )

    def on_race_control(self, msg):
        flag = int(msg.track_flag)
        active = flag == self.fcy_value
        if flag != self.latest_track_flag:
            self.get_logger().info(
                f"simulator track flag changed {self.latest_track_flag} -> {flag}; "
                f"FCY constraint {'ON' if active else 'OFF'}"
            )
        self.latest_track_flag = flag
        self.active = active

    def on_position(self, msg):
        self.current_v_mem = float(msg.v_mem_now)

    def publish(self):
        msg = EnvConstraint()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.v_env = self.fcy_speed if self.active else V_UNCONSTRAINED
        msg.binding = bool(
            self.active
            and self.current_v_mem is not None
            and self.fcy_speed < self.current_v_mem
        )
        msg.source = EnvConstraint.FLAG if self.active else EnvConstraint.NONE
        msg.gap_m = float("nan")
        msg.ttc_s = float("nan")
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FlagConstraintNode()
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
