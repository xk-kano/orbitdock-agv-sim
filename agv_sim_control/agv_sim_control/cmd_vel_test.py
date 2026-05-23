import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor


def parameter_as_float(node, name):
    value = node.get_parameter(name).value
    return float(value)


class CmdVelTest(Node):
    def __init__(self):
        super().__init__("cmd_vel_test")
        dynamic = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("cmd_vel_topic", "/agv/cmd_vel")
        self.declare_parameter("linear_speed", 0.45, dynamic)
        self.declare_parameter("angular_speed", 0.80, dynamic)
        self.declare_parameter("segment_duration", 2.0, dynamic)
        self.declare_parameter("publish_rate", 20.0, dynamic)

        self.cmd_vel_topic = (
            self.get_parameter("cmd_vel_topic").get_parameter_value().string_value
        )
        self.linear_speed = parameter_as_float(self, "linear_speed")
        self.angular_speed = parameter_as_float(self, "angular_speed")
        self.segment_duration = parameter_as_float(self, "segment_duration")
        self.publish_rate = parameter_as_float(self, "publish_rate")
        self.publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)

    def publish_for(self, label, linear, angular):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        period = 1.0 / self.publish_rate
        end_time = time.monotonic() + self.segment_duration

        self.get_logger().info(
            f"{label}: linear.x={linear:+.2f} angular.z={angular:+.2f}"
        )
        while rclpy.ok() and time.monotonic() < end_time:
            self.publisher.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(period)

    def stop(self):
        msg = Twist()
        for _ in range(10):
            self.publisher.publish(msg)
            time.sleep(0.02)

    def run_test(self):
        self.get_logger().info(f"Publishing Twist test commands to {self.cmd_vel_topic}")
        self.publish_for("forward", self.linear_speed, 0.0)
        self.publish_for("rotate_left", 0.0, self.angular_speed)
        self.publish_for("rotate_right", 0.0, -self.angular_speed)
        self.stop()
        self.get_logger().info("test complete; robot stopped")


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelTest()
    try:
        node.run_test()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
