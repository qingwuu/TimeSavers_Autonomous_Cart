"""Safety chain: /cmd_vel -> ros/speed_zones.py (no driving forward with something within 0.5 m ahead, no backing up
into something right behind; also caps forward speed when something is 2.5 / 5 m ahead) -> /cmd_vel_checked ->
Nav2 collision monitor (slows or stops any motion, turning in place included, that would bring the cart outline into
a lidar point; corners swing out to 0.9 m) -> /cmd_vel_safe (what Isaac drives from).
Included by explore.launch.py and navigate.launch.py.
"""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

ROS = Path(__file__).resolve().parent.parent


def generate_launch_description():
    real = os.environ.get("CART_REAL") == "1"   # set by explore_real.launch.py
    params = [os.environ.get("CART_NAV2_PARAMS", str(ROS / "config/nav2.yaml"))]
    load = [] if real else [  # needs wheel torques; the real drivers don't report them yet
        ExecuteProcess(cmd=["python3", str(ROS / "load_estimator.py")], output="screen")]  # load -> speed limits
    return LaunchDescription(load + [
        ExecuteProcess(cmd=["python3", str(ROS / "costmap_points.py")], output="screen"),
        ExecuteProcess(cmd=["python3", str(ROS / "speed_zones.py")], output="screen"),  # forward-only slow zones
    ] + ([] if real else [
        # On the real cart (Jazzy) Nav2's navigation_launch.py starts and manages the collision monitor itself,
        # with the same nav2.yaml settings (cmd_vel_checked -> cmd_vel_safe); a second copy here clashes.
        Node(package="nav2_collision_monitor", executable="collision_monitor", output="screen",
             parameters=params),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_safety",
             output="screen",
             parameters=[{"use_sim_time": not real, "autostart": True, "node_names": ["collision_monitor"]}]),
    ]))
