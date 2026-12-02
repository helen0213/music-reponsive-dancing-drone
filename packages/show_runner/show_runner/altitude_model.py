"""Vertical-only ROS simulation for the Part D playback checkpoint."""
import math
import time

import rclpy
from sensor_msgs.msg import Range
from rclpy.qos import qos_profile_sensor_data
from drone_primitives.primitives_node import PrimitivesNode


class AltitudeModel(PrimitivesNode):
    def __init__(self):
        super().__init__()
        self.range_pub = self.create_publisher(Range, "show/model_range", qos_profile_sensor_data)
        self.height = 0.0
        self.last_sample = time.monotonic()

    def request_arm(self):
        pass

    def request_disarm(self):
        pass

    def send_setpoint(self, position, yaw, velocity, yaw_rate):
        now = time.monotonic()
        # First-order tracking response with a chosen 80 ms time constant.
        self.height += (float(position[2]) - self.height) * (-math.expm1(-(now - self.last_sample) / 0.08))
        self.last_sample = now
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "model_bottom_range"
        msg.radiation_type = Range.INFRARED
        msg.min_range, msg.max_range, msg.range = 0.0, 5.0, self.height
        self.range_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AltitudeModel()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
