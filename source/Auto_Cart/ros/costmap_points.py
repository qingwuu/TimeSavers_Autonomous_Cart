#!/usr/bin/env python3
"""Hand the safety check (collision monitor) what the cart remembers, not just what it sees right now.

The camera only looks forward. When the cart turns in place next to a forklift it drove past, the forklift body
is behind it, out of view, and the lidars only see the wheels under it. The local costmap still remembers the
body (the camera marked it). This node publishes every lethal cell of the local costmap as a point on
/costmap_points, and the collision monitor uses those points like a sensor, so turns are checked against them too.

Started by ros/launch/safety.launch.py. Nothing here is sim-specific, so the same node runs on the real cart.
"""
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

SIM_TIME = "false" if __import__("os").environ.get("CART_REAL") == "1" else "true"  # real cart: CART_REAL=1

LETHAL = 100   # value of an obstacle cell in the published costmap (inflation is 1..99)
HEIGHT = 0.3   # m, z given to the points: inside the collision monitor's height band


class CostmapPoints(Node):
    def __init__(self):
        super().__init__("costmap_points")
        self.pub = self.create_publisher(PointCloud2, "costmap_points", 1)
        self.create_subscription(OccupancyGrid, "local_costmap/costmap", self.on_grid, 1)

    def on_grid(self, m):
        g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        ys, xs = np.nonzero(g >= LETHAL)
        res, o = m.info.resolution, m.info.origin.position  # rolling local costmap: never rotated
        pts = np.column_stack([o.x + (xs + 0.5) * res, o.y + (ys + 0.5) * res,
                               np.full(len(xs), HEIGHT)]).astype(np.float32)
        self.pub.publish(point_cloud2.create_cloud_xyz32(m.header, pts))


def main():
    rclpy.init(args=["--ros-args", "-p", f"use_sim_time:={SIM_TIME}"])
    try:
        rclpy.spin(CostmapPoints())
    except KeyboardInterrupt:  # Ctrl+C
        pass


if __name__ == "__main__":
    main()
