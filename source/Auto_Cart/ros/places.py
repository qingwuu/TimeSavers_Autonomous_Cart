#!/usr/bin/env python3
"""Teach the cart named places on the map, and send it to them.

  places.py save A     remember where the cart is right now as "A" (the "button" on the real cart)
  places.py go B       drive to "B" with Nav2 (Nav2 must be running, WASD teleop must be stopped)
  places.py list       show the saved places
  places.py show       draw the saved places in RViz (keep it running; add a MarkerArray display on /places)

Places are kept in maps/places.yaml as x, y (m) and yaw (rad) in the map frame, so they belong to one map.
Run through the ROS container, for example:
  ~/Auto_Cart/tools/ros2.sh python3 /users/4/mkhit002/Auto_Cart/ros/places.py save A
"""
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

SIM_TIME = "false" if __import__("os").environ.get("CART_REAL") == "1" else "true"  # real cart: CART_REAL=1

PLACES = Path(__file__).resolve().parent.parent / "maps/places.yaml"


def load():
    return yaml.safe_load(PLACES.read_text()) or {} if PLACES.exists() else {}


def current_pose():
    node = rclpy.create_node("places_save")
    tf = Buffer()
    TransformListener(tf, node)
    end = time.monotonic() + 10.0  # real seconds; sim time jumps when the first /clock message arrives
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if tf.can_transform("map", "base_link", rclpy.time.Time()):
            t = tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return {"x": round(t.translation.x, 3), "y": round(t.translation.y, 3), "yaw": round(yaw, 3)}
    sys.exit("No map -> base_link transform. Is Nav2 (or SLAM) running and the sim playing?")


def show():
    """Publish each place as an arrow, its name and the cart outline parked there, re-reading the file every 2 s."""
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from visualization_msgs.msg import Marker, MarkerArray
    node = rclpy.create_node("places_show")
    pub = node.create_publisher(MarkerArray, "places", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    # cart outline in base_link, same as the Nav2 footprint
    outline = [(0.80, 0.42), (0.80, -0.42), (-0.80, -0.42), (-0.80, 0.42), (0.80, 0.42)]

    def publish():
        from geometry_msgs.msg import Point
        msg = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, (name, p) in enumerate(sorted(load().items())):
            c, s = math.cos(p["yaw"]), math.sin(p["yaw"])
            for k, kind in enumerate((Marker.ARROW, Marker.TEXT_VIEW_FACING, Marker.LINE_STRIP)):
                m = Marker(type=kind, id=3 * i + k, ns="places")
                m.header.frame_id = "map"
                m.pose.position.x, m.pose.position.y = p["x"], p["y"]
                m.pose.orientation.z, m.pose.orientation.w = math.sin(p["yaw"] / 2), math.cos(p["yaw"] / 2)
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.5, 0.0, 1.0
                if kind == Marker.ARROW:
                    m.scale.x, m.scale.y, m.scale.z = 0.8, 0.12, 0.12
                elif kind == Marker.TEXT_VIEW_FACING:
                    m.pose.position.z = 1.0
                    m.scale.z = 0.5
                    m.text = name
                else:
                    m.scale.x = 0.04
                    m.points = [Point(x=x, y=y) for x, y in outline]
                msg.markers.append(m)
        pub.publish(msg)

    publish()
    node.create_timer(2.0, publish)
    print("Drawing places on /places. Ctrl+C to stop.")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


def go(place):
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    nav = BasicNavigator()
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.header.stamp = nav.get_clock().now().to_msg()
    goal.pose.position.x, goal.pose.position.y = place["x"], place["y"]
    goal.pose.orientation.z = math.sin(place["yaw"] / 2)
    goal.pose.orientation.w = math.cos(place["yaw"] / 2)
    nav.waitUntilNav2Active()
    nav.goToPose(goal)
    try:
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                print(f"\r{fb.distance_remaining:6.2f} m to go", end="", flush=True)
    except KeyboardInterrupt:
        nav.cancelTask()
        print("\ncancelled")
        return
    print("\n" + {TaskResult.SUCCEEDED: "arrived", TaskResult.CANCELED: "cancelled",
                  TaskResult.FAILED: "failed (see the Nav2 terminal for why)"}.get(nav.getResult(), "unknown result"))


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ("save", "go", "list", "show") or \
            (sys.argv[1] in ("save", "go") and len(sys.argv) < 3):
        sys.exit(__doc__)
    cmd, places = sys.argv[1], load()
    if cmd == "list":
        print(yaml.safe_dump(places) if places else "no places saved yet")
        return
    rclpy.init(args=["--ros-args", "-p", f"use_sim_time:={SIM_TIME}"])
    if cmd == "show":
        show()
        return
    name = sys.argv[2]
    if cmd == "save":
        places[name] = current_pose()
        PLACES.write_text(yaml.safe_dump(places))
        print(f"saved {name}: {places[name]}")
    elif name not in places:
        sys.exit(f"unknown place {name!r}; saved: {', '.join(places) or 'none'}")
    else:
        go(places[name])


if __name__ == "__main__":
    main()
