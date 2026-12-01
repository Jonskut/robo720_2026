#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

CONVEYOR_AMPLITUDE_M = 0.02
CONVEYOR_PERIOD_S = 60.0


class ConveyorDriver(Node):
    def __init__(self):
        super().__init__("conveyor_driver")
        self.publisher = self.create_publisher(
            Float64,
            "/model/conveyor/joint/belt_slider/cmd_pos",
            10,
        )
        self.started_at = time.monotonic()
        self.timer = self.create_timer(0.05, self.publish_position)

    def publish_position(self):
        elapsed = time.monotonic() - self.started_at
        position = CONVEYOR_AMPLITUDE_M * math.sin(
            2.0 * math.pi * elapsed / CONVEYOR_PERIOD_S
        )
        self.publisher.publish(Float64(data=position))


def main(args=None):
    rclpy.init(args=args)
    node = ConveyorDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
