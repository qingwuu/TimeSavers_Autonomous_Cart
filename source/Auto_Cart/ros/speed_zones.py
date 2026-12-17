#!/usr/bin/env python3
"""Slow-down zones that limit only the cart's FORWARD speed.

The Nav2 collision monitor (Humble) can slow the cart down when something is near, but it scales every motion:
with a wall 2.6 m ahead it also cut turning on the spot and backing away to 15%, and the cart crawled through a
turn until Nav2 gave up ("no progress"). So the slow-down zones live here instead, and only cap the speed Nav2's
controller drives forward at (topic /speed_limit). The hard stop at 0.5 m stays in the collision monitor.

  far zone:  something up to FAR m ahead of the cart's front (FAR_SIDE beside)  -> at most FAR_SPEED
  near zone: something up to NEAR m ahead (NEAR_SIDE beside)                    -> at most NEAR_SPEED
  (4+ points needed, like the collision monitor; lidar /scan and the remembered costmap points /costmap_points)

The hard stop is here too, and it knows the direction: /cmd_vel -> this node -> /cmd_vel_checked -> collision
monitor -> /cmd_vel_safe.
  stop ahead:  something up to STOP_AHEAD m in front of the cart's front (STOP_SIDE beside) -> no driving FORWARD
  stop behind: something up to STOP_BEHIND m behind its back                              -> no driving BACKWARD
Turning and driving away stay allowed. (The Humble collision monitor's stop zone stopped every motion: a person who
stopped 0.4 m in front of the cart froze it for good, it could not even back away. The monitor still checks that
no motion, turning included, brings the outline into anything.)

Camera blocked (real cart, 2026-12-07): ros/camera_persist.py publishes /camera/blocked ("" = clear view, else why)
for every camera frame. While it says blocked (a hand on the lens, someone right in front of it: the D455 gives no
depth closer than ~0.4 m, so neither the lidars at knee height nor the costmap saw that), and for CAM_HOLD s after,
the cart does not move AT ALL: forward, backward and turning on the spot are all zeroed (Levon, 2026-12-07: a person
may jump right in front of it or hold a hand on the lens; a turn swings the front corners into them, and backing up
blind is not allowed either). Every command source passes here (Nav2's controller and behaviors, explore.py's own
escape / back-out moves, teleop), and a cart already moving gets a zero command at once. The same when the camera's
frames stop for CAM_STALE s (no moving blind); not before the first frame (the camera starts after this node; and
CART_NO_CAMERA=1 runs).
The reason is published on /speed_zones/stop_reason ("" = none).

The top speed for the cart's load (ros/load_estimator.py, topic /load_max_speed) caps it all the time.

Started by ros/launch/safety.launch.py. Nothing here is sim-specific.
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

DIRECT_HOLD = 0.5  # s, /cmd_vel (teleop, tests) outranks the Nav2 smoother this long after its last message
CAM_HOLD = 1.0     # s all motion stays held after the camera's last blocked frame
CAM_STALE = 2.0    # s without camera frames (after the first one): all motion held (1 s tripped under CPU load)
SIM_TIME = "false" if __import__("os").environ.get("CART_REAL") == "1" else "true"  # real cart: CART_REAL=1

FRONT, BACK, HALF = 0.80, -0.80, 0.42  # cart outline, m from its center
FAR, FAR_SIDE, FAR_SPEED = 5.0, 0.35, 1.0      # m ahead of the front, m beside, m/s
NEAR, NEAR_SIDE, NEAR_SPEED = 2.5, 0.25, 0.3
MIN_POINTS = 4
STOP_AHEAD, STOP_BEHIND, STOP_SIDE, STOP_POINTS = 0.5, 0.15, 0.1, 3
RATE = 10.0  # Hz
# Real cart only (CART_REAL=1): no turning on the spot while anything is inside the circle the cart's corners sweep
# (corner radius 0.90 m + SPIN_MARGIN). A spin recovery on 2026-12-06 swung a corner to ~2 cm of an object: the lidars
# are blind closer than 0.2 m, so the object vanished from the scan as the corner came round.
REAL = __import__("os").environ.get("CART_REAL") == "1"
SPIN_MARGIN = 0.10
SPIN_RADIUS = math.hypot(FRONT, HALF) + SPIN_MARGIN
SWEEP_ANGLE = 0.6   # rad: a turn on the spot is checked this far ahead, in its own direction (left / right)
SWEEP_STEPS = 12
SPIN_LINEAR = 0.05  # m/s: slower than this counts as turning on the spot
SPIN_HOLD = 2.0     # s the rule stays on after the last point inside the circle (no flicker at the edge)
SPIN_TICKS = 3      # ...and only switches on after that many ticks in a row (0.3 s) with points inside: the real
                    # lidars give a few stray points beside the cart in ~1 scan out of 10 (2026-12-06), which on
                    # their own would block turning almost all the time. A real object stays.
# This rule (and the collision monitor's cart + 15 cm outline) stop the cart before a corner gets within ~0.25 m of
# anything, i.e. before the object can drop into a lidar's 0.2 m blind circle. (Keeping near obstacles in the costmap
# for good was tried first: then a person who once stood next to the cart blocked turning forever.)


def sweep_hits(xy, direction):
    """How many points the cart's outline + SPIN_MARGIN would touch while turning on the spot by up to SWEEP_ANGLE
    in this direction (+1 left, -1 right). Turning the cart by +a is the same as turning the points by -a around
    its centre. Only points outside the outline count (the lidars cannot see inside it)."""
    if len(xy) == 0:
        return 0
    r = np.hypot(xy[:, 0], xy[:, 1])
    outside = (np.abs(xy[:, 0]) > FRONT) | (np.abs(xy[:, 1]) > HALF)
    p = xy[outside & (r < math.hypot(FRONT + SPIN_MARGIN, HALF + SPIN_MARGIN))]  # farther: no turn can reach it
    if len(p) == 0:
        return 0
    hit = np.zeros(len(p), dtype=bool)
    for a in np.linspace(0.0, SWEEP_ANGLE, SWEEP_STEPS + 1):
        c, s = math.cos(-direction * a), math.sin(-direction * a)
        px, py = c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]
        hit |= (np.abs(px) < FRONT + SPIN_MARGIN) & (np.abs(py) < HALF + SPIN_MARGIN)
    return int(np.sum(hit))


class SpeedZones(Node):
    def __init__(self):
        super().__init__("speed_zones")
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(SpeedLimit, "speed_limit", 1)
        self.latest = {}
        self.create_subscription(LaserScan, "/scan", lambda m: self.latest.__setitem__("lidar", m), 5)
        self.create_subscription(PointCloud2, "/costmap_points", lambda m: self.latest.__setitem__("memory", m), 5)
        self.limit = None
        self.load_max = 0.0  # 0 = no load-based cap (yet)
        self.create_subscription(Float32, "load_max_speed", lambda m: setattr(self, "load_max", float(m.data)), 1)
        self.stop_fwd = self.stop_back = False
        # the camera's view (see the top of this file): last frame time, blocked until, why
        self.cam_last, self.cam_block_until, self.cam_why = None, -1e9, ""
        self.create_subscription(String, "/camera/blocked", self.on_camera, 10)
        self.reason_pub = self.create_publisher(String, "/speed_zones/stop_reason",
                                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.reason = None
        # turning on the spot, per direction: +1 = left (counter-clockwise), -1 = right
        self.no_turn = {1: False, -1: False}
        self.turn_seen = {1: -1e9, -1: -1e9}
        self.turn_ticks = {1: 0, -1: 0}
        self.out = self.create_publisher(Twist, "cmd_vel_checked", 1)
        self.create_subscription(Twist, "cmd_vel", self.on_direct, 1)
        # Jazzy's Nav2 velocity smoother publishes on cmd_vel_smoothed (Humble remapped it to cmd_vel). If it sends
        # (zeros, say) while someone drives on /cmd_vel by hand, /cmd_vel wins for DIRECT_HOLD s after its last message.
        self.create_subscription(Twist, "cmd_vel_smoothed", self.on_smoothed, 1)
        self.direct_time = -1e9
        self.cam_held = False      # the camera stopped all motion at the last check
        self.moving_out = False    # the last command passed on was not all zero
        self.create_timer(1.0 / RATE, self.tick)

    def points(self, msg):
        """The message's points as x, y in base_link."""
        try:
            t = self.tf.lookup_transform("base_link", msg.header.frame_id, rclpy.time.Time()).transform
        except Exception:
            return np.zeros((0, 2))
        if isinstance(msg, LaserScan):
            r = np.array(msg.ranges)
            a = msg.angle_min + msg.angle_increment * np.arange(len(r))
            ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
            xy = np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])
        else:
            xy = np.array([[p[0], p[1]] for p in point_cloud2.read_points(msg, ("x", "y"), skip_nans=True)])
            if len(xy) == 0:
                return np.zeros((0, 2))
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        return np.column_stack([t.translation.x + c * xy[:, 0] - s * xy[:, 1],
                                t.translation.y + s * xy[:, 0] + c * xy[:, 1]])

    def on_camera(self, msg):
        now = time.monotonic()
        self.cam_last = now
        if msg.data:
            self.cam_block_until, self.cam_why = now + CAM_HOLD, msg.data

    def camera_stop(self, now):
        """Why the camera says the cart must not move at all now ('' = it does not)."""
        if self.cam_last is None:
            return ""
        if now - self.cam_last > CAM_STALE:
            # held on for CAM_HOLD s after the frames come back too, as after a blocked frame
            self.cam_block_until = max(self.cam_block_until, now + CAM_HOLD)
            self.cam_why = f"camera frames had stopped (for {now - self.cam_last:.1f} s or more)"
            return f"no camera frames for over {CAM_STALE:.0f} s"
        if now < self.cam_block_until:
            return "camera blocked or something right in front of it: " + self.cam_why
        return ""

    def tick(self):
        pts = [self.points(m) for m in list(self.latest.values())]
        xy = np.concatenate(pts) if pts else np.zeros((0, 2))
        x, y = xy[:, 0], np.abs(xy[:, 1])
        ahead = x > FRONT
        near = np.sum(ahead & (x <= FRONT + NEAR) & (y <= HALF + NEAR_SIDE))
        far = np.sum(ahead & (x <= FRONT + FAR) & (y <= HALF + FAR_SIDE))
        side = y <= HALF + STOP_SIDE
        fwd = bool(np.sum(ahead & (x <= FRONT + STOP_AHEAD) & side) >= STOP_POINTS)
        back = bool(np.sum((x < BACK) & (x >= BACK - STOP_BEHIND) & side) >= STOP_POINTS)
        cam = self.camera_stop(time.monotonic())
        reason = "; ".join(w for w in ("something right in front" if fwd else "",
                                        "something right behind" if back else "",
                                        cam + ": no motion at all" if cam else "") if w)
        if reason != self.reason:
            self.reason_pub.publish(String(data=reason))
            self.reason = reason
        if bool(cam) != self.cam_held:
            self.get_logger().info(f"STOP: {cam}, no motion at all (forward, backward, turning)" if cam
                                   else "camera view clear: motion allowed again")
        self.cam_held = bool(cam)
        if cam and self.moving_out:
            self.out.publish(Twist())  # stop a cart already moving even if no new command comes
            self.moving_out = False
        if fwd != self.stop_fwd:
            self.get_logger().info("STOP: something right in front, no driving forward" if fwd else "front clear")
        if back != self.stop_back:
            self.get_logger().info("STOP: something right behind, no backing up" if back else "back clear")
        self.stop_fwd, self.stop_back = fwd, back
        if REAL:
            for d in (1, -1):
                hit = sweep_hits(xy, d) >= STOP_POINTS
                self.turn_ticks[d] = self.turn_ticks[d] + 1 if hit else 0
                if self.turn_ticks[d] >= SPIN_TICKS:
                    self.turn_seen[d] = time.monotonic()
                blocked = time.monotonic() - self.turn_seen[d] < SPIN_HOLD
                if blocked != self.no_turn[d]:
                    side = "left" if d > 0 else "right"
                    self.get_logger().info(f"STOP: turning {side} on the spot would swing the cart into something"
                                           if blocked else f"turning {side} on the spot allowed")
                self.no_turn[d] = blocked
        limit = NEAR_SPEED if near >= MIN_POINTS else FAR_SPEED if far >= MIN_POINTS else 0.0  # 0 = no limit
        if self.load_max > 0.0:
            limit = min(limit, self.load_max) if limit else self.load_max
        if limit != self.limit:
            self.get_logger().info(f"forward speed limit: {limit:.1f} m/s" if limit else "no speed limit")
        self.limit = limit
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = float(limit)
        self.pub.publish(msg)


    def on_direct(self, msg):
        self.direct_time = time.monotonic()
        self.on_cmd(msg)

    def on_smoothed(self, msg):
        if time.monotonic() - self.direct_time > DIRECT_HOLD:
            self.on_cmd(msg)

    def on_cmd(self, msg):
        if self.camera_stop(time.monotonic()):
            # camera blocked or blind: nothing moves (checked on every command, not only at the 10 Hz tick)
            self.out.publish(Twist())
            self.moving_out = False
            return
        if self.stop_fwd and msg.linear.x > 0.0:
            # an ARC forward (the controller steering past something) must not become a turn on the spot: with the
            # forward part cut, its turn part alone swung the cart toward the very thing ahead (2026-12-07: a chair
            # front-left, 0.4 m away; the controller still steered left, the cart pivoted left into it, stopped,
            # pivoted left again, stuck). Hold still instead; a deliberate turn on the spot (Nav2's rotate-to-heading
            # sends no forward speed) still passes, checked below.
            msg.linear.x = 0.0
            msg.angular.z = 0.0
        if self.stop_back and msg.linear.x < 0.0:
            msg.linear.x = 0.0
        if abs(msg.linear.x) < SPIN_LINEAR and msg.angular.z != 0.0 \
                and self.no_turn[1 if msg.angular.z > 0 else -1]:
            msg.angular.z = 0.0
        self.moving_out = any((msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z))
        self.out.publish(msg)


def main():
    rclpy.init(args=["--ros-args", "-p", f"use_sim_time:={SIM_TIME}"])
    try:
        rclpy.spin(SpeedZones())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
