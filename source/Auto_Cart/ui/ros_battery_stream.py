"""Stream an existing ROS BatteryState topic as newline-delimited JSON over stdout."""

import argparse
import json
import signal
import sys
import time

from battery_telemetry import from_ros_battery


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import BatteryState

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("topic")
    parser.add_argument("--source", default="Remote Jetson · ROS BatteryState")
    options = parser.parse_args()
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    rclpy.init(args=[])
    node = rclpy.create_node("cart_battery_export", enable_rosout=False, start_parameter_services=False)
    last_sent = -1.0

    def receive(message):
        nonlocal last_sent
        now = time.monotonic()
        if now - last_sent < 1:
            return
        try:
            sample = from_ros_battery(message, options.source)
        except ValueError as exc:
            print(exc, file=sys.stderr)
            return
        if sample:
            print(json.dumps(sample, allow_nan=False), flush=True)
            last_sent = now

    node.create_subscription(BatteryState, options.topic, receive,
                             QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
