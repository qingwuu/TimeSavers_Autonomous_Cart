"""Restart only Nav2 (one component container) without touching SLAM, the lidars, the camera or cart_base.

Uses the same nav2 params file the running stack generated (CART_NAV2_PARAMS, e.g. /tmp/real_xxx_nav2.yaml), so a
fresh generation is not needed. Stop the old container first (kill -INT its pid).
  CART_NAV2_PARAMS=/tmp/real_xxx_nav2.yaml ros2 launch ros/launch/nav2_only.launch.py
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter

NAV2 = Path(get_package_share_directory("nav2_bringup")) / "launch"


def generate_launch_description():
    params = os.environ["CART_NAV2_PARAMS"]
    return LaunchDescription([
        SetParameter(name="bond_timeout", value=10.0),
        Node(package="rclcpp_components", executable="component_container_isolated", name="nav2_container",
             output="screen", parameters=[params, {"autostart": True, "use_sim_time": False}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(NAV2 / "navigation_launch.py")),
                                 launch_arguments={"params_file": params, "use_sim_time": "false",
                                                   "use_composition": "True",
                                                   "container_name": "nav2_container"}.items()),
    ])
