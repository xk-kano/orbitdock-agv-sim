import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


HELP_TEXT = """
AGV keyboard teleop

  W/S : forward / backward
  A/D : rotate left / right
  X   : stop linear motion
  Z/C : curve left / curve right while moving
  Q/E : increase / decrease speed
  Space : emergency stop
  H   : show this help
  Ctrl+C : quit
"""


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("keyboard_teleop")
        self.declare_parameter("cmd_vel_topic", "/agv/cmd_vel")
        self.declare_parameter("publish_rate", 20.0)
        self.declare_parameter("linear_speed", 0.45)
        self.declare_parameter("angular_speed", 0.80)
        self.declare_parameter("speed_step", 0.05)
        self.declare_parameter("max_linear_speed", 1.0)
        self.declare_parameter("max_angular_speed", 1.6)

        self.cmd_vel_topic = (
            self.get_parameter("cmd_vel_topic").get_parameter_value().string_value
        )
        self.publish_rate = (
            self.get_parameter("publish_rate").get_parameter_value().double_value
        )
        self.linear_speed = (
            self.get_parameter("linear_speed").get_parameter_value().double_value
        )
        self.angular_speed = (
            self.get_parameter("angular_speed").get_parameter_value().double_value
        )
        self.speed_step = (
            self.get_parameter("speed_step").get_parameter_value().double_value
        )
        self.max_linear_speed = (
            self.get_parameter("max_linear_speed").get_parameter_value().double_value
        )
        self.max_angular_speed = (
            self.get_parameter("max_angular_speed").get_parameter_value().double_value
        )

        self.publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.linear = 0.0
        self.angular = 0.0
        self.timer = self.create_timer(1.0 / self.publish_rate, self.publish_cmd)

        self.get_logger().info(f"Publishing Twist commands to {self.cmd_vel_topic}")
        print(HELP_TEXT)
        self.print_status()

    def publish_cmd(self):
        msg = Twist()
        msg.linear.x = self.linear
        msg.angular.z = self.angular
        self.publisher.publish(msg)

    def stop(self):
        self.linear = 0.0
        self.angular = 0.0
        self.publish_cmd()

    def print_status(self):
        status = (
            f"target linear={self.linear:+.2f} m/s angular={self.angular:+.2f} rad/s "
            f"| step speed={self.linear_speed:.2f}/{self.angular_speed:.2f}"
        )
        print(status, flush=True)
        self.get_logger().info(status)

    def clamp(self):
        self.linear = max(-self.max_linear_speed, min(self.max_linear_speed, self.linear))
        self.angular = max(
            -self.max_angular_speed, min(self.max_angular_speed, self.angular)
        )

    def adjust_speed(self, sign):
        self.linear_speed = max(
            self.speed_step,
            min(self.max_linear_speed, self.linear_speed + sign * self.speed_step),
        )
        self.angular_speed = max(
            self.speed_step,
            min(self.max_angular_speed, self.angular_speed + sign * self.speed_step),
        )

    def handle_key(self, key):
        key = key.lower()
        if key == "w":
            self.linear = self.linear_speed
            self.angular = 0.0
        elif key == "s":
            self.linear = -self.linear_speed
            self.angular = 0.0
        elif key == "a":
            self.linear = 0.0
            self.angular = self.angular_speed
        elif key == "d":
            self.linear = 0.0
            self.angular = -self.angular_speed
        elif key == "z":
            self.linear = self.linear_speed
            self.angular = self.angular_speed
        elif key == "c":
            self.linear = self.linear_speed
            self.angular = -self.angular_speed
        elif key == "x":
            self.linear = 0.0
        elif key == " ":
            self.stop()
        elif key == "q":
            self.adjust_speed(+1)
        elif key == "e":
            self.adjust_speed(-1)
        elif key == "h":
            print(HELP_TEXT)
        else:
            return

        self.clamp()
        self.print_status()


def open_keyboard_stream(node):
    if sys.stdin.isatty():
        node.get_logger().info("Reading keyboard input from stdin")
        return sys.stdin, False

    try:
        stream = open("/dev/tty", "r")
        node.get_logger().info("Reading keyboard input from /dev/tty")
        return stream, True
    except OSError as exc:
        node.get_logger().error(
            "keyboard_teleop needs an interactive terminal. "
            "Run it from a terminal with `ros2 run agv_sim_control keyboard_teleop` "
            f"or make sure /dev/tty is available: {exc}"
        )
        return None, False


def read_key(input_stream, timeout):
    readable, _, _ = select.select([input_stream], [], [], timeout)
    if readable:
        return input_stream.read(1)
    return None


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()

    input_stream, should_close_stream = open_keyboard_stream(node)
    if input_stream is None:
        node.destroy_node()
        rclpy.shutdown()
        return 1

    original_settings = termios.tcgetattr(input_stream)
    tty.setcbreak(input_stream.fileno())
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            key = read_key(input_stream, 0.0)
            if key:
                node.handle_key(key)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        termios.tcsetattr(input_stream, termios.TCSADRAIN, original_settings)
        if should_close_stream:
            input_stream.close()
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
