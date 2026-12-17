"""Frames the URDF does not have: the camera "optical" frames (Z out of the lens, X right, Y down), which is how
Isaac (and the real D455 driver) publish camera data. Included by explore.launch.py, navigate.launch.py and
explore_real.launch.py.

Real cart (CART_REAL=1): the camera's mounting angle is measured, not taken from the URDF. This publishes
base_link -> camera_link_real from ros/config/camera_mount_real.yaml (made by tools/calibrate_camera.py), and the
optical frames hang off camera_link_real. The sim keeps camera_link from the URDF.
"""
import os
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch_ros.actions import Node

REAL = os.environ.get("CART_REAL") == "1"
MOUNT_FILE = Path(__file__).resolve().parent.parent / "config" / "camera_mount_real.yaml"
PARENT = "camera_link_real" if REAL else "camera_link"


def static_tf(name, parent, child, x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    return Node(package="tf2_ros", executable="static_transform_publisher", name=name, output="log",
                arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                           "--roll", str(roll), "--pitch", str(pitch), "--yaw", str(yaw),
                           "--frame-id", parent, "--child-frame-id", child],
                parameters=[{"use_sim_time": not REAL}])


def optical(child):
    # standard ROS rotation from a body frame (X forward) to an optical frame
    return static_tf(f"tf_{child}", PARENT, child, roll=-1.5707963, yaw=-1.5707963)


def generate_launch_description():
    nodes = [optical("camera_depth_optical_frame"), optical("camera_color_optical_frame")]
    if REAL:
        m = yaml.safe_load(MOUNT_FILE.read_text())
        nodes.append(static_tf("tf_camera_link_real", "base_link", "camera_link_real",
                               **{k: float(m[k]) for k in ("x", "y", "z", "roll", "pitch", "yaw")}))
    return LaunchDescription(nodes)
