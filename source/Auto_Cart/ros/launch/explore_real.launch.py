"""Mapping a new area with the REAL cart: the same as explore.launch.py, but on real hardware and wall-clock time.

Starts: the 4 lidars (lidars_real.launch.py), the Arduino wheel driver (ros/cart_base.py: /cmd_vel_safe -> wheels,
encoders -> /odom), the IMU (/imu/data, logged only for now), the D455 depth camera, scan filter, cart model, safety chain, SLAM and Nav2.
Differences from the sim settings (made on the fly, the sim files are not changed):
  - use_sim_time false everywhere (CART_REAL=1 tells the scripts)
  - SLAM corrects the drifting wheel odometry with scan matching, and closes loops
  - top speed capped at MAX_SPEED m/s (Nav2 and cart_base), turning at MAX_TURN rad/s
  - no load estimator (it needs wheel torques; the real drivers don't report them yet)

Before running: wheels on the ground, area clear, someone holding an e-stop. The Arduino must be running cart_drive
0.3.3+, and nothing else may have its port open (stop any other bridge first).
Run:
  source /opt/ros/jazzy/setup.bash && source ~/rplidar_ws/install/setup.bash
  ros2 launch ~/Auto_Cart/ros/launch/explore_real.launch.py
Unlock the Arduino after the e-stop latch (e-stops released):  ros2 topic pub --once /cart_enable std_msgs/msg/Empty
Then in a second terminal (same two source lines, plus export CART_REAL=1):
  drive by hand:    python3 ~/Auto_Cart/ros/teleop_wasd.py
  or let it explore: python3 ~/Auto_Cart/ros/explore.py --name real_first --no-stop --max-hours 0.25
Save the map:  ros2 run nav2_map_server map_saver_cli -f ~/Auto_Cart/maps/<name>
"""
import math
import os
import re
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter

os.environ["CART_REAL"] = "1"        # read by the included launch files and every script started below
# UDP only: the Jetson's FastDDS shared-memory transport is half broken and silently loses messages between
# some process pairs (lost service answers, links that never reconnect). Every node this launch starts inherits it.
os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(
    Path(__file__).resolve().parent.parent / "config" / "fastdds_udp_only.xml")

LAUNCH = Path(__file__).resolve().parent
ROS = LAUNCH.parent
NAV2 = Path(get_package_share_directory("nav2_bringup")) / "launch"
SLAM = Path(get_package_share_directory("slam_toolbox")) / "launch"
MAX_SPEED = 0.3    # m/s, first runs
MAX_TURN = 0.3     # rad/s (0.5 on 2026-12-06 swung a corner to within a few cm of an object)
# Real-cart safety margin: the sim's collision-monitor outline is the cart + 2 cm, so "approach" let a turning cart
# creep to ~2 cm of an object (2026-12-06, e-stopped). On the real cart the outline is the cart + MARGIN: any motion
# (turning included) that would bring that bigger outline into a lidar/camera point is slowed to a stop.
# The outline depends on the direction of motion (a Jazzy velocity_polygon): driving forward, the BACK edge has only
# AWAY_MARGIN; backing up, the FRONT edge. A point already inside the outline freezes EVERY motion (the monitor
# then sees a collision at time 0), so with one fixed cart + 15 cm outline a wall 14 cm behind the cart stopped it
# driving forward, away from the wall, for good (run explore_20261206_2335; tested offline on Jazzy's monitor).
# Turning on the spot keeps MARGIN all round (the corners swing out).
MARGIN = 0.15      # m
BOND_TIMEOUT = 10.0  # s, see the Nav2 include below
AWAY_MARGIN = 0.05 # m, the edge the cart drives away from
# CART_NO_CAMERA=1: lidar-only run (no D455; the camera layers and the monitor's depth source are dropped)
NO_CAMERA = os.environ.get("CART_NO_CAMERA") == "1"
# CART_NO_LIDARS=1: don't start the lidars here (they run in their own lidars_real.launch.py process, so this
# launch can be restarted without closing the lidar ports, which hangs the lidar hub until it is replugged)
NO_LIDARS = os.environ.get("CART_NO_LIDARS") == "1"
# CART_NO_BASE=1: don't start cart_base here (ros/explore_ctl.py starts it, and keeps it across stack restarts)
NO_BASE = os.environ.get("CART_NO_BASE") == "1"
# Camera marks only from points seen in 3 of the last 4 frames (ros/camera_persist.py): single-frame depth speckles
# became remembered "table tops". CART_NO_CAMERA_PERSIST=1: the camera_layer marks from the raw cloud as before.
PERSIST = not NO_CAMERA and os.environ.get("CART_NO_CAMERA_PERSIST") != "1"
# Nav2 in ONE process (2026-12-07, CPU): as 11 processes each idle Nav2 server cost 7-12 % of a core (DDS discovery
# and housekeeping per process; load ~40 on 6 cores, controller missing its 10 Hz). Composed into one
# component_container_isolated (each server keeps its own thread, as in nav2_bringup's own bringup_launch.py) that
# overhead is paid once. CART_NAV2_SEPARATE=1: the old way, one process per server.
COMPOSE = os.environ.get("CART_NAV2_SEPARATE") != "1"
# scan_filter and camera_persist in C++ (ros/cpp/cart_fast, 2026-12-07: ~4-5 % of a core each instead of 20-80 %;
# same topics and rules, compared on a recorded bag: identical scans). Built with
#   cd ros/cpp && colcon build --packages-select cart_fast
# Used when built; CART_PY_FILTERS=1: the Python nodes.
FAST = ROS / "cpp" / "install" / "cart_fast" / "lib" / "cart_fast"
USE_FAST = os.environ.get("CART_PY_FILTERS") != "1" and (FAST / "scan_filter").exists() \
    and (FAST / "camera_persist").exists()


LATTICE = """      plugin: nav2_smac_planner::SmacPlannerLattice
      allow_unknown: true
      tolerance: 0.5
      max_iterations: 1000000
      max_on_approach_iterations: 1000
      max_planning_time: 3.0
      analytic_expansion_ratio: 3.5
      analytic_expansion_max_length: 3.0
      analytic_expansion_max_cost: 200.0
      analytic_expansion_max_cost_override: false
      reverse_penalty: 2.0
      change_penalty: 0.05
      non_straight_penalty: 1.05
      cost_penalty: 2.0
      rotation_penalty: 5.0
      retrospective_penalty: 0.015
      lattice_filepath: /opt/ros/jazzy/share/nav2_smac_planner/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json
      lookup_table_size: 20.0
      cache_obstacle_heuristic: true
      allow_reverse_expansion: false
      smooth_path: true
      smoother:
        max_iterations: 1000
        w_smooth: 0.3
        w_data: 0.2
        tolerance: 1.0e-10
        do_refinement: true
        refinement_num: 2
"""

# Jazzy's navigation_launch.py always starts the docking server, which will not start without a dock plugin.
# The cart has no dock yet: give it the stock one so Nav2 comes up (it is never asked to dock).
DOCKING = """
docking_server:
  ros__parameters:
    use_sim_time: false
    base_frame: base_link
    fixed_frame: odom
    dock_plugins: ['simple_charging_dock']
    simple_charging_dock:
      plugin: 'opennav_docking::SimpleChargingDock'
      use_battery_status: false
      use_stall_detection: false
"""


def real_copy(src, edits, append=""):
    text = (ROS / "config" / src).read_text()
    for pattern, repl in edits:
        text, n = re.subn(pattern, repl, text, flags=re.M)
        if n == 0:
            raise RuntimeError(f"{src}: no match for {pattern!r}")
    text += append
    f = tempfile.NamedTemporaryFile("w", prefix="real_", suffix="_" + src, delete=False)
    f.write(text)
    f.close()
    return f.name



def octagon(fx, hy, margin, front=None, back=None):
    """Points '[[x0, y0], ...]' (Jazzy wants polygon points as a string of pairs; Humble, used with Isaac: a flat list) of the outline +-fx x +-hy grown by margin at the sides, front
    (default margin) at the front and back (default margin) at the back, corners cut at 45 deg."""
    f = margin if front is None else front
    b = margin if back is None else back
    c = math.sqrt(0.5)
    pts = [(fx + f, hy), (fx + f * c, hy + margin * c), (fx, hy + margin), (-fx, hy + margin),
           (-fx - b * c, hy + margin * c), (-fx - b, hy), (-fx - b, -hy), (-fx - b * c, -hy - margin * c),
           (-fx, -hy - margin), (fx, -hy - margin), (fx + f * c, -hy - margin * c), (fx + f, -hy)]
    return "'[" + ", ".join(f"[{round(x, 3)}, {round(y, 3)}]" for x, y in pts) + "]'"


def monitor_outline(indent):
    """The real collision monitor's FootprintApproach polygon type and points: a velocity_polygon (see MARGIN)."""
    i = indent
    sub = [("forward", octagon(0.80, 0.42, MARGIN, back=AWAY_MARGIN), 0.02, 5.0),
           ("backward", octagon(0.80, 0.42, MARGIN, front=AWAY_MARGIN), -5.0, -0.02),
           ("turn", octagon(0.80, 0.42, MARGIN), -0.02, 0.02)]
    text = (f"{i}type: velocity_polygon\n{i}action_type: approach\n{i}holonomic: false\n"
            f"{i}velocity_polygons: [{', '.join(n for n, *_ in sub)}]\n")
    for name, pts, lo, hi in sub:
        text += (f"{i}{name}:\n{i}  points: {pts}\n{i}  linear_min: {lo}\n{i}  linear_max: {hi}\n"
                 f"{i}  theta_min: -5.0\n{i}  theta_max: 5.0\n")
    return text

def generate_launch_description():
    slam_yaml = real_copy("slam.yaml", [
        (r"use_sim_time: true", "use_sim_time: false"),
        (r"use_scan_matching: false", "use_scan_matching: true"),
        (r"do_loop_closing: false", "do_loop_closing: true"),
        # map->odom is stamped with the last scan slam_toolbox took + this. On the busy Jetson it fell 1.1-2.5 s
        # behind (2026-12-07): the controller then could not place the cart on its path ("Unable to transform robot
        # pose into global plan's frame") and A-to-B trips stopped every ~12 s. map->odom changes slowly: 1 s is safe.
        (r"transform_timeout: [0-9.]+", "transform_timeout: 1.0"),
    ])
    nav2_yaml = real_copy("nav2.yaml", [
        (r"use_sim_time: true", "use_sim_time: false"),
        # the Jetson is busy: 20 ms for Nav2's servers to accept a request made every goal fail at once
        (r"default_server_timeout: [0-9]+", "default_server_timeout: 1000"),
        # Nav2's default navigate_to_pose BT minus its BackUp recovery (reversing is blind to anything above the
        # lidars; 2026-12-06 the back-left corner hit a table top) and minus Spin (each failed plan turned the cart
        # 90 deg on the spot; run explore_20261207_0023 turned a full circle in place). Recovery is a Wait only.
        (r"^(\s*)(default_server_timeout: 1000)$",
         r"\1\2\n\1default_nav_to_pose_bt_xml: " + str(ROS / "config" / "bt" / "navigate_to_pose_real.xml")),
        # collision monitor outline: cart + MARGIN, smaller on the edge the cart drives away from (see MARGIN),
        # corners cut at 45 deg. A plain rectangle reached MARGIN*1.41 out past each corner: an object 19 cm off a
        # corner on the diagonal sat inside it and froze the cart in a corridor end (2026-12-06).
        (r"^(\s*)type: polygon\n\s*action_type: approach\n\s*points: \[0\.82, 0\.44, 0\.82, -0\.44, -0\.82, -0\.44, "
         r"-0\.82, 0\.44\]\n", lambda m: monitor_outline(m.group(1))),
        # costmaps: spin/back-up recoveries and the planner check the outline padded by 10 cm
        (r"^(\s*)(footprint: '\[\[0\.80.*')$", r"\1\2\n\1footprint_padding: 0.10"),
        # behavior_server's Spin publishes /cmd_vel directly (not through the smoother): cap it too
        (r"max_rotational_vel: [0-9.]+", f"max_rotational_vel: {MAX_TURN}"),
        (r"min_rotational_vel: [0-9.]+", "min_rotational_vel: 0.1"),
        (r"desired_linear_vel: [0-9.]+", f"desired_linear_vel: {MAX_SPEED}"),
        (r"(max_velocity:\n\s*- )[0-9.]+(\n\s*- [0-9.]+\n\s*- )[0-9.]+", rf"\g<1>{MAX_SPEED}\g<2>{MAX_TURN}"),
        (r"(min_velocity:\n\s*- )-?[0-9.]+(\n\s*- [0-9.]+\n\s*- )-?[0-9.]+", rf"\g<1>-0.1\g<2>-{MAX_TURN}"),
        # Jazzy plugin names use "::" (Humble: "/"), and bt_navigator loads its default BT plugins itself
        # (listing them again in plugin_lib_names fails on Jazzy)
        (r"plugin: (nav2_[a-z_]+)/(\w+)", r"plugin: \1::\2"),
        # planner: Smac lattice (differential drive: arcs + turns on the spot, forward only) instead of NavFn. NavFn plans
        # for the cart's centre only: at the door out of the room at A its path cut the corner diagonally and the
        # 1.6 m cart's padded corner touched the wall ("collision ahead", 2026-12-07). The lattice planner checks the
        # whole padded outline at every pose. OFF by default (CART_LATTICE=1 turns it on): it plans forward only and
        # finds no path at all when the padded outline already touches something (run explore_20261207_1920: a post
        # in front, something close behind: "no valid path" to every frontier, exploration STOPPED), and explore.py's
        # turn handling expects centre-line paths.
        ] + ([] if os.environ.get("CART_LATTICE") != "1" else [
        (r"(\n    GridBased:\n)      plugin: nav2_navfn_planner::NavfnPlanner\n      tolerance: 0\.5\n      use_astar: false\n"
         r"      allow_unknown: true\n", r"\1" + LATTICE),
        ]) + [
        (r"^    plugin_lib_names:\n(    - .*\n)+", ""),
        # camera memory in 3D (both costmaps): a flat layer let the camera's own view of the floor under a table
        # erase the table-top marks it had just made (2026-12-06: the back-left corner then hit that table top).
        # A voxel is cleared only when a camera ray passes through it; lidars never clear this layer.
        (r"^(\s*)camera_layer:\n(\s*)plugin: nav2_costmap_2d::ObstacleLayer\n",
         r"\1camera_layer:\n\2plugin: nav2_costmap_2d::VoxelLayer\n\2z_resolution: 0.125\n\2z_voxels: 16\n"
         r"\2origin_z: 0.0\n\2unknown_threshold: 15\n\2mark_threshold: 0\n\2publish_voxel_map: false\n"),
        (r"obstacle_max_range: 4\.0 ", "obstacle_max_range: 3.0 "),   # camera only (the lidar source has 6.0)
        (r"raytrace_max_range: 4\.5", "raytrace_max_range: 3.5"),
    ] + ([
        # the camera_layer's marking source reads the persistence-filtered cloud (clearing and the collision monitor
        # keep the raw one)
        (r"(depth_mark:\n\s*topic: )/camera/depth/points", r"\1/camera/depth/marks"),
        # ... and clears from the camera's own cloud plus a ray through each brief mark (a hand, someone passing)
        # that has not been seen again for 3 s (2026-12-07: such marks stayed for good)
        (r"(depth_clear:\n\s*topic: )/camera/depth/points", r"\1/camera/depth/clear"),
    ] if PERSIST else []) + [
        # the real D455 driver (below) publishes its point cloud here
        (r"topic: /camera/depth/points", "topic: /camera/depth/color/points"),
    ] + ([(r"^      - camera_layer\n", ""), (r"^    - depth\n", "")] if NO_CAMERA else []), append=DOCKING)
    os.environ["CART_NAV2_PARAMS"] = nav2_yaml   # safety.launch.py's collision monitor uses the same copy

    def include(path, args=None):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments=(args or {}).items())

    return LaunchDescription(([] if NO_LIDARS else [include(LAUNCH / "lidars_real.launch.py")]) + [
    ] + ([] if NO_BASE else [
        ExecuteProcess(cmd=["python3", str(ROS / "cart_base.py"), "--ros-args", "-p", f"max_speed:={MAX_SPEED}"],
                       output="screen"),
    ]) + [
        ExecuteProcess(cmd=["python3", str(ROS / "imu_tm151.py")], output="screen",
                       respawn=True, respawn_delay=3.0),   # its USB port can vanish for a moment after a hub replug
        # D455 depth -> /camera/depth/color/points in camera_depth_optical_frame (the safety chain and both costmaps
        # need it: the collision monitor stops the cart while any of its sources is silent). Its own TF is off:
        # sensors.launch.py + the URDF give camera_link -> optical frames.
    ] + ([] if NO_CAMERA else [
      # started 12 s after the lidars and IMU: with everything opening at once, lidar and IMU links timed out
      TimerAction(period=12.0, actions=[
        Node(package="realsense2_camera", executable="realsense2_camera_node", name="camera", namespace="",
             output="screen",
             parameters=[{"enable_color": False, "enable_infra1": False, "enable_infra2": False,
                          "enable_gyro": False, "enable_accel": False,
                          "depth_module.depth_profile": "424x240x15",
                          # the filter is "pointcloud" on x86 builds, "pointcloud__neon_" on the Jetson (ARM) build
                          "pointcloud.enable": True, "pointcloud.stream_filter": 0,  # 0: no color texture
                          "pointcloud.allow_no_texture_points": True,
                          "pointcloud__neon_.enable": True, "pointcloud__neon_.stream_filter": 0,
                          "pointcloud__neon_.allow_no_texture_points": True,
                          "publish_tf": False,
                          "decimation_filter.enable": True,
                          "decimation_filter.filter_magnitude": 4}]),   # fewer points: the voxel layer costs CPU
      ]),
    ]) + ([
        ExecuteProcess(cmd=[str(FAST / "camera_persist")] if USE_FAST else ["python3", str(ROS / "camera_persist.py")],
                       output="screen"),
    ] if PERSIST else []) + [
        ExecuteProcess(cmd=[str(FAST / "scan_filter")] if USE_FAST else ["python3", str(ROS / "scan_filter.py")],
                       output="screen"),
        ExecuteProcess(cmd=["python3", str(ROS / "show_cart.py")], output="screen"),
        include(LAUNCH / "safety.launch.py"),
        include(LAUNCH / "sensors.launch.py"),
        include(SLAM / "online_async_launch.py", {"slam_params_file": slam_yaml, "use_sim_time": "false"}),
        # bond_timeout: Nav2's lifecycle manager shuts ALL of Nav2 down when one node misses its heartbeat for this
        # long (default 4 s). On the overloaded Jetson the controller missed it once (2026-12-07 05:35) and Nav2
        # went down mid-session (bt_navigator then hung). navigation_launch.py gives the lifecycle manager only
        # autostart and node_names, so it is set here for the nodes this include starts.
        TimerAction(period=8.0, actions=[
            SetParameter(name="bond_timeout", value=BOND_TIMEOUT)] + ([
            Node(package="rclcpp_components", executable="component_container_isolated", name="nav2_container",
                 output="screen", parameters=[nav2_yaml, {"autostart": True, "use_sim_time": False}])]
            if COMPOSE else []) + [
            include(NAV2 / "navigation_launch.py", {"params_file": nav2_yaml, "use_sim_time": "false",
                                                    "use_composition": str(COMPOSE), "container_name": "nav2_container"})]),
    ])
