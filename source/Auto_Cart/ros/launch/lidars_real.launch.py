"""The four real RPLIDAR A2M12 corner lidars (rplidar_ros driver).

Publishes /scan_<corner> in frame lidar_<corner>_real. These frames are published here (base_link -> lidar_<corner>_real),
NOT taken from the URDF: on 2026-12-06 the URDF frames (all four rolled 180 deg, no yaw) drew the room rotated
differently per lidar (fake walls next to the cart). Fitting the four scans to each other in an open room (walls 2-3 m
away) plus a person standing at the front-left corner gave the mounts in MOUNTS below: all four hang upside down
(roll 180 deg, as built) and are turned 90 deg, the left pair one way and the right pair the other
(the RPLIDAR's 0 deg is not along the cart's X axis). The sim keeps the URDF frames. ros/scan_filter.py merges into /scan.
Ports are the adapters' stable /dev/serial/by-id names, so this works without the udev rule
(hardware/udev/99-auto-cart.rules gives shorter /dev/lidar_<corner> names).

Run:  source ~/rplidar_ws/install/setup.bash && ros2 launch ~/Auto_Cart/ros/launch/lidars_real.launch.py
Tested 2026-12-05: all four at 11-12 Hz, 1800 points per scan. The Acer USB hub stays up while they run, but
hangs when the ports are closed: replug it after stopping the lidars, before starting them again.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

BY_ID = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_{}-if00-port0"
ADAPTERS = {  # corner -> CP2102 adapter serial (found 2026-12-05 by spinning each lidar in turn)
    "front_left": "34da2b8da17b45499ff94d7c589ee2b4",
    "front_right": "7e5ac2d9f9bb3d46ade982a9796c75cd",
    "rear_left": "90f8ae5b820a494a92ed5bcd40031f11",
    "rear_right": "1dd6129d343ea643bba6242b54cae5ed",
}


# corner -> x, y, z, roll, pitch, yaw (m, rad) of the lidar frame in base_link (position from the URDF)
MOUNTS = {
    "front_left": (0.70757, 0.33051, 0.10460, 3.14159265, 0.0, -1.5707963),
    "front_right": (0.70757, -0.33051, 0.10460, 3.14159265, 0.0, 1.5707963),
    "rear_left": (-0.70757, 0.33051, 0.10460, 3.14159265, 0.0, -1.5707963),
    "rear_right": (-0.70757, -0.33051, 0.10460, 3.14159265, 0.0, 1.5707963),
}


def mount(corner):
    x, y, z, r, p, yaw = MOUNTS[corner]
    return Node(package="tf2_ros", executable="static_transform_publisher", name=f"tf_lidar_{corner}_real",
                output="log", parameters=[{"use_sim_time": False}],
                arguments=["--x", str(x), "--y", str(y), "--z", str(z), "--roll", str(r), "--pitch", str(p),
                           "--yaw", str(yaw), "--frame-id", "base_link", "--child-frame-id", f"lidar_{corner}_real"])


def lidar(corner, serial):
    return Node(package="rplidar_ros", executable="rplidar_node", name=f"rplidar_{corner}", output="screen",
                parameters=[{"channel_type": "serial",
                             "serial_port": BY_ID.format(serial),
                             "serial_baudrate": 256000,
                             "frame_id": f"lidar_{corner}_real",
                             "inverted": False,
                             "angle_compensate": True,
                             "scan_mode": "Sensitivity"}],
                remappings=[("scan", f"scan_{corner}")])


def generate_launch_description():
    return LaunchDescription([mount(c) for c in ADAPTERS] + [lidar(c, s) for c, s in ADAPTERS.items()])
