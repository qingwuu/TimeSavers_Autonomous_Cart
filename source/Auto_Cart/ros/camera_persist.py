#!/usr/bin/env python3
"""Only let the costmaps mark camera obstacles that stay put for a few frames (real cart).

The D455's depth has speckles and flying pixels: a single frame can put a point 0.5 m up in thin air, and the
camera_layer (a VoxelLayer that only a camera ray through the same voxel clears) then remembers it as a table top
that is not there. This node sits between the camera cloud and the camera_layer's *marking* source:

  /camera/depth/color/points (every frame) -> this node -> /camera/depth/marks -> camera_layer depth_mark

Each frame, the points 0.12 - 2.0 m above the floor (the band depth_mark marks; lower ones are the lidars' job) are
put in a 5 cm voxel grid fixed in the odom frame (so a still object keeps its voxels while the cart moves). A point is
passed on only if its voxel was also hit in at least HITS - 1 of the previous WINDOW - 1 frames (default: seen in 3
of the last 4 frames). The points passed on are the camera's own, in the camera frame and with the frame's stamp,
so the costmap's range limits and ray origins are unchanged.

Camera blocked (2026-12-07): a hand on the lens or a person right at it gives NO depth (the D455 sees nothing
closer than ~0.4 m), so before this nothing stopped the cart for it. Each frame this node publishes /camera/blocked
(std_msgs/String: "" = clear view, else why; see BlockCheck): ros/speed_zones.py then stops ALL motion (forward,
backward, turning), also for 1 s after, and when the camera's frames stop. A blocked frame is never marked (it also
restarts the 3-of-4 count), and points closer than min_range (0.45 m) to the camera are never marked: what is that close is passing (a hand, a
person), not something to remember.

Brief marks expire (/camera/depth/clear, the camera_layer's clearing source; 2026-12-07): a VoxelLayer clears a
voxel only when a camera ray passes through it to a point behind, so where the camera saw nothing behind (open space,
ceiling out of range, the spot now outside the view) a mark stayed for good: a person who stood in front of the cart
for a moment, a hand. This node remembers each voxel it passed on and in how many frames. A voxel passed on in fewer
than brief_frames frames and not seen again for expire_s gets a clearing ray: a point just behind it on the line from
the camera, added to the camera's own cloud. A voxel seen for longer (a table top, a shelf) never gets one: only a
real depth ray clears it, as before. No ray is made if it would cross such a long-seen voxel on its way.
Only marks INSIDE the camera's current view expire (VIEW_H x VIEW_V half-angles, min_range - max_range; 2026-12-07):
"not seen for expire_s" must mean the camera looked there and saw nothing, not that it looked elsewhere. Without
this, table tops glimpsed briefly and the edges of a table that came into view late were erased while the cart
looked away (offline: tools/camera_fade_test.sh). A brief mark out of view waits until the camera faces it again.

Not filtered (on purpose): the camera_layer's clearing source and the collision monitor read the raw cloud, so
clearing is as before and the monitor still reacts to anything at once.
If the camera-to-odom transform is not available the high points are passed on unfiltered (as before this node).

Started by ros/launch/explore_real.launch.py (real cart only; the sim does not use it).
"""
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

SIM_TIME = "false" if __import__("os").environ.get("CART_REAL") == "1" else "true"  # real cart: CART_REAL=1

PATH_HALF = 0.52   # m, half the cart's width (0.42) + 10 cm: "in front of the cart" for the near test
VIEW_H, VIEW_V = 43.0, 28.5   # deg, half-angles of the view a mark must be in to expire (D455 depth: 87 x 58 deg)
# the floor band (m, odom z) for the "floor hidden" test: the real floor read ~8.6 cm BELOW z = 0 at 1-3 m (camera
# pitch in camera_mount_real.yaml ~2.5 deg off; 2026-12-07), so with +-8 cm it "vanished" and held the cart all run.
# Nothing real is below the floor, so everything down to -0.5 m counts.
FLOOR_LOW, FLOOR_HIGH = -0.5, 0.08
OFFSET = 1 << 20
# A wall is not "something at the lens" (2026-12-07, run explore_20261207_1815: the cart turned on the spot next to a
# wall, the wall came within 0.44 m of the camera, and the near test froze all motion for good). Near points count
# as a wall when the lidars (merged /scan, base_link) see something under them that is WALL_SPAN or wider: then the
# lidar stops in speed_zones and the collision monitor handle it (they still allow turning / backing away). A person
# at the lens (legs: two small blobs, < WALL_SPAN) or something the lidars do not see still stops all motion.
WALL_MATCH = 0.15   # m, a lidar point this close (xy) to a near point is "under it"
WALL_SPAN = 0.6     # m
SCAN_FRESH = 0.5    # s
# CPU (2026-12-07): with the clearing rays worked out every frame this node fell to 1-4 frames/s after a few
# minutes (84 % of a core; speed_zones then held the cart for "no camera frames"). Now the rays are worked out every
# CLEAR_EVERY s, at most MAX_RAYS per go; the blocked test still runs on every frame.
CLEAR_EVERY = 0.5   # s
MAX_RAYS = 300   # voxel index offset so keys are non-negative (+-52 km at 5 cm)


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def voxel_keys(p, voxel):
    """One int64 per point: its voxel in a grid of size voxel (p: N x 3 in a fixed frame)."""
    k = np.floor(p / voxel).astype(np.int64) + OFFSET
    return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]


def in_camera_view(p, optical, min_range, max_range):
    """Mask of the camera-frame points p inside the camera's view (VIEW_H x VIEW_V, min_range - max_range)."""
    fwd, side, up = (p[:, 2], p[:, 0], -p[:, 1]) if optical else (p[:, 0], p[:, 1], p[:, 2])
    r = np.linalg.norm(p, axis=1)
    return ((fwd > 0) & (np.abs(np.arctan2(side, fwd)) < np.radians(VIEW_H))
            & (np.abs(np.arctan2(up, fwd)) < np.radians(VIEW_V)) & (r > min_range) & (r < max_range))


class Persist:
    """The frame-to-frame part, free of ROS (tested on its own): feed each frame's high points (fixed frame)."""

    def __init__(self, voxel=0.05, hits=3, window=4):
        self.voxel, self.hits = voxel, hits
        self.history = deque(maxlen=window - 1)   # voxel keys (sorted, unique) of the previous frames

    def keep(self, fixed_pts):
        """Boolean mask of the points whose voxel was hit in >= hits of the last window frames, this one included."""
        # per voxel, not per point (a table top puts several points in each voxel), with binary search in the
        # previous frames' sorted keys: ~10x cheaper than np.isin on every point
        keys, inverse = np.unique(voxel_keys(fixed_pts, self.voxel), return_inverse=True)
        count = np.ones(len(keys), np.int16)
        for old in self.history:
            if len(old):
                i = np.minimum(np.searchsorted(old, keys), len(old) - 1)
                count += old[i] == keys
        self.history.append(keys)
        return (count >= self.hits)[inverse.ravel()]


class BlockCheck:
    """Is the camera's view blocked right now (a hand on the lens, someone right in front of it)? Free of ROS.

    The D455 gives no depth closer than ~0.4 m, so a hand on the lens or a person at it is NOT a near point: it is
    missing points. Three tests, any one blocks:
    - near: at least near_points points closer than near_range (0.45 m) to the camera, in the cart's path (within its
      width + 10 cm, not the floor; a side wall 0.3 m beside the cart in a corridor is not in front of it);
    - blind: fewer than blind_count x the usual number of points with depth (lens covered);
    - no floor: fewer than floor_frac x the usual floor points (the floor 0.9 - 3 m ahead always gives depth; if it is
      gone, something is between the camera and it) AND fewer than sparse_frac x the usual points; for relearn_s at
      most, then the new view becomes the usual one. "Usual" = median of the last history unblocked frames."""

    def __init__(self, near_range=0.45, near_points=30, blind_count=0.25, floor_frac=0.4, history=45,
                 sparse_frac=0.6, relearn_s=5.0):
        self.near_range, self.near_points = near_range, near_points
        self.sparse_frac, self.relearn_s, self.floor_since = sparse_frac, relearn_s, None
        self.blind_count, self.floor_frac = blind_count, floor_frac
        self.counts = deque(maxlen=history)
        self.floors = deque(maxlen=history)

    @staticmethod
    def _usual(d):
        return float(np.median(d)) if len(d) >= 5 else None

    def check(self, dist, floor=None, in_path=None, now=None):
        """dist: each valid point's distance (m) to the camera; floor: number of floor points (None: unknown);
        in_path: mask of the points in the cart's path (None: all). Returns None for a clear view, else the reason."""
        n = len(dist)
        d = dist if in_path is None else dist[in_path]
        near = int(np.count_nonzero(d < self.near_range))
        if near >= self.near_points:
            return f"something {float(np.min(d)):.2f} m from the camera, in front of the cart"
        usual = self._usual(self.counts)
        if usual and n < self.blind_count * usual:
            return f"camera covered or blind ({n} points with depth instead of about {usual:.0f})"
        usual_floor = self._usual(self.floors)
        # "floor hidden" only together with a sparse frame (2026-12-07, run explore_20261207_1734: the floor alone
        # read low for a whole run - camera pitch off by ~2.5 deg - and held the cart for good). A covered lens or
        # someone right at it also makes the frame sparse, so that case still stops the cart.
        if (floor is not None and usual_floor and usual_floor >= 50 and floor < self.floor_frac * usual_floor
                and usual and n < self.sparse_frac * usual):
            now = time.monotonic() if now is None else now
            if self.floor_since is None:
                self.floor_since = now
            if now - self.floor_since < self.relearn_s:
                return (f"the floor in front is hidden ({floor} floor points instead of about {usual_floor:.0f}) "
                        f"and the view is sparse ({n} points instead of about {usual:.0f})")
            # held this long for it alone: the scene changed (not a hand on the lens: that is 'blind' above);
            # learn the new usual instead of holding the cart for good
        self.floor_since = None
        self.counts.append(n)
        if floor is not None:
            self.floors.append(floor)
        return None


class Memory:
    """The voxels passed on (fixed frame), how often and when, free of ROS (tested on its own)."""

    def __init__(self, voxel=0.05, brief_frames=10, expire_s=3.0, sends=5, forget_s=900.0):
        self.voxel, self.brief, self.expire, self.sends, self.forget = voxel, brief_frames, expire_s, sends, forget_s
        self.seen = {}    # key -> [frames, last time, clearing rays sent]
        self.last_sweep = -1e9

    def note(self, keys, now):
        for k in np.unique(keys).tolist():
            e = self.seen.get(k)
            if e is None:
                self.seen[k] = [1, now, 0]
            else:
                e[0] += 1
                e[1] = now
                e[2] = 0

    def centre(self, k):
        k = np.asarray(k, np.int64)
        i = np.column_stack([(k >> 42) & ((1 << 21) - 1), (k >> 21) & ((1 << 21) - 1), k & ((1 << 21) - 1)]) - OFFSET
        return (i + 0.5) * self.voxel

    def clearing_points(self, origin, now, behind=0.15, in_view=None, max_rays=MAX_RAYS):
        """Fixed-frame points just behind each expired brief voxel, on the line from origin (the camera).
        in_view(centres) -> mask: only voxels the camera looks at right now expire (out of view they wait).
        At most max_rays voxels per call (the rest wait for the next call): each costs a Python loop."""
        if now - self.last_sweep > 10.0:   # forgetting walks the whole memory: not every frame
            self.last_sweep = now
            for k in [k for k, e in self.seen.items() if now - e[1] > self.forget]:
                del self.seen[k]
        due = [k for k, e in self.seen.items() if e[0] < self.brief and now - e[1] > self.expire]
        if due and in_view is not None:
            due = [k for k, ok in zip(due, in_view(self.centre(due))) if ok]
        due = due[:max_rays]
        if not due:
            return np.zeros((0, 3), np.float32)
        long_seen = np.array(sorted(k for k, e in self.seen.items() if e[0] >= self.brief), np.int64)
        c = self.centre(due)
        d = c - origin
        dist = np.linalg.norm(d, axis=1, keepdims=True)
        u = d / np.maximum(dist, 1e-6)
        ends = c + u * behind
        ok = np.ones(len(due), bool)
        if len(long_seen):
            # would the ray pass near a long-seen voxel (a table top)? "Near": the costmap's voxels are 12.5 cm tall,
            # so a ray 5 cm below a table top still clears it there: check +-2 voxels up/down and +-1 sideways
            off = np.array([(dx << 42) | (dy << 21) | dz for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                            for dz in (-2, -1, 0, 1, 2)], np.int64)
            for j in range(len(due)):
                t = np.arange(0.0, dist[j, 0] + behind, self.voxel / 2)
                kk = np.unique(voxel_keys(origin + u[j] * t[:, None], self.voxel))
                kk = (kk[:, None] + off[None, :]).ravel()
                pos = np.minimum(np.searchsorted(long_seen, kk), len(long_seen) - 1)
                ok[j] = not np.any(long_seen[pos] == kk)
        for j, k in enumerate(due):
            e = self.seen[k]
            e[2] += 1
            if e[2] >= self.sends or not ok[j]:
                del self.seen[k]   # done (or cannot be cleared without crossing a table top: left as it is)
        return ends[ok].astype(np.float32)


def lidar_wall(near_xy, lidar_xy, match=WALL_MATCH, span=WALL_SPAN):
    """Do the lidars see a wall (an object WALL_SPAN or wider) under these near camera points? Both in base_link xy."""
    if len(near_xy) == 0 or len(lidar_xy) == 0:
        return False
    if len(near_xy) > 400:
        near_xy = near_xy[:: len(near_xy) // 400 + 1]
    lo, hi = near_xy.min(0) - match, near_xy.max(0) + match
    cand = lidar_xy[np.all((lidar_xy >= lo) & (lidar_xy <= hi), axis=1)]
    if len(cand) < 3:
        return False
    d = np.min(np.linalg.norm(cand[:, None, :] - near_xy[None, :, :], axis=2), axis=1)
    under = cand[d < match]
    if len(under) < 3:
        return False
    return float(np.max(np.linalg.norm(under - under[0], axis=1))) >= span / 2 and \
        float(np.linalg.norm(under.max(0) - under.min(0))) >= span


class CameraPersist(Node):
    def __init__(self):
        super().__init__("camera_persist")
        self.declare_parameter("input", "/camera/depth/color/points")
        self.declare_parameter("output", "/camera/depth/marks")
        self.declare_parameter("fixed_frame", "odom")
        self.declare_parameter("voxel", 0.05)          # m
        self.declare_parameter("hits", 3)              # frames a voxel must be seen in ...
        self.declare_parameter("window", 4)            # ... out of this many (this one included)
        self.declare_parameter("min_z", 0.12)          # m above the floor (fixed frame z), as depth_mark
        self.declare_parameter("max_z", 2.0)
        self.declare_parameter("max_range", 3.2)       # m from the camera (depth_mark stops at 3.0)
        self.declare_parameter("min_range", 0.45)      # m from the camera: closer points are never marked
        self.declare_parameter("near_range", 0.45)     # m: near_points points this close to the camera: blocked
        # (0.6 until 2026-12-07: speed_zones stops forward driving 0.5 m before an object, ~0.55 m from the lens, so
        # a cart stopped at a wall then froze for good, no turn or back-up either; run explore_20261207_1805)
        self.declare_parameter("near_points", 30)
        self.declare_parameter("blind_count", 0.25)    # fewer points with depth than this x the usual: blocked
        self.declare_parameter("floor_frac", 0.4)      # fewer floor points than this x the usual: blocked
        self.declare_parameter("blocked_output", "/camera/blocked")
        self.declare_parameter("clear_output", "/camera/depth/clear")   # clearing cloud (see the top of this file)
        self.declare_parameter("brief_frames", 10)     # a voxel passed on in fewer frames than this is "brief" ...
        self.declare_parameter("expire_s", 3.0)        # ... and gets a clearing ray once unseen for this long
        p = lambda n: self.get_parameter(n).value
        self.fixed = p("fixed_frame")
        self.min_z, self.max_z, self.max_range, self.min_range = p("min_z"), p("max_z"), p("max_range"), p("min_range")
        self.block = BlockCheck(p("near_range"), p("near_points"), p("blind_count"), p("floor_frac"))
        self.blocked_pub = self.create_publisher(String, p("blocked_output"), 10)
        self.was_blocked = ""
        self.cam_base = None
        self.covered_frames = 0
        self.persist = Persist(p("voxel"), p("hits"), p("window"))
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointCloud2, p("output"), qos_profile_sensor_data)
        self.clear_pub = self.create_publisher(PointCloud2, p("clear_output"), qos_profile_sensor_data)
        self.memory = Memory(p("voxel"), p("brief_frames"), p("expire_s"))
        self.create_subscription(PointCloud2, p("input"), self.on_cloud, qos_profile_sensor_data)
        self.lidar_xy, self.lidar_t = np.zeros((0, 2), np.float32), -1e9
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.frames = self.passed = self.seen = self.cleared = 0
        self.last_clear = -1e9
        self.create_timer(30.0, self.report)

    def on_scan(self, m):
        r = np.asarray(m.ranges, np.float32)
        a = m.angle_min + m.angle_increment * np.arange(len(r), dtype=np.float32)
        ok = np.isfinite(r) & (r > 0.05) & (r < 3.0)   # only what is near matters here
        self.lidar_xy = np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])
        self.lidar_t = time.monotonic()

    def report(self):
        if not self.frames and self.covered_frames:
            self.get_logger().warn(f"all {self.covered_frames} frames of the last 30 s blocked: {self.was_blocked}")
        if self.frames:
            self.get_logger().info(f"{self.frames} frames: {self.passed} of {self.seen} high points passed "
                                   f"({100.0 * self.passed / max(self.seen, 1):.0f} %)"
                                   + (f"; {self.covered_frames} frames blocked (not marked)"
                                      if self.covered_frames else "")
                                   + (f"; {self.cleared} clearing rays for brief marks" if self.cleared else ""))
        self.frames = self.passed = self.seen = self.covered_frames = self.cleared = 0

    def blocked(self, header, why):
        self.blocked_pub.publish(String(data=why or ""))
        if why and not self.was_blocked:
            self.get_logger().warn(f"camera view blocked: {why}")
        elif self.was_blocked and not why:
            self.get_logger().info("camera view clear again")
        self.was_blocked = why or ""

    def on_cloud(self, msg):
        raw = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True).astype(np.float32)
        raw = raw.reshape(-1, 3)
        d2 = np.einsum("ij,ij->i", raw, raw)
        dist = np.sqrt(d2)
        try:
            t = self.tf.lookup_transform(self.fixed, msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except Exception:  # tf2 exceptions: try the latest transform (the camera mount is fixed to the cart)
            try:
                t = self.tf.lookup_transform(self.fixed, msg.header.frame_id, Time())
            except Exception as e:
                t = None
                self.get_logger().warn(f"no {self.fixed} <- {msg.header.frame_id} transform ({e}); "
                                       "passing the camera points on unfiltered", throttle_duration_sec=10.0)
        floor = in_path = None
        try:   # the camera mount is fixed: base_link <- camera once
            if self.cam_base is None:
                b = self.tf.lookup_transform("base_link", msg.header.frame_id, Time()).transform
                self.cam_base = (quat_matrix(b.rotation).astype(np.float32),
                                 np.array([b.translation.x, b.translation.y, b.translation.z], np.float32))
            br, bo = self.cam_base
            base = raw @ br.T + bo
            in_path = (np.abs(base[:, 1]) < PATH_HALF) & (base[:, 2] > 0.05) & (base[:, 0] > 0.0)
            near = in_path & (dist < self.block.near_range)
            if (np.count_nonzero(near) >= self.block.near_points and time.monotonic() - self.lidar_t < SCAN_FRESH
                    and lidar_wall(base[near, :2], self.lidar_xy)):
                in_path = in_path & ~near   # a wall the lidars see: theirs to handle (see WALL_SPAN)
                self.get_logger().info("near points are a wall the lidars see: not holding all motion for it",
                                       throttle_duration_sec=10.0)
        except Exception:  # tf2: not yet; every point counts
            pass
        if t is not None:
            r, tr = t.transform.rotation, t.transform.translation
            rot, org = quat_matrix(r).astype(np.float32), np.array([tr.x, tr.y, tr.z], np.float32)
            fixed_all = raw @ rot.T + org
            flat = np.hypot(fixed_all[:, 0] - org[0], fixed_all[:, 1] - org[1])
            floor = int(np.count_nonzero((fixed_all[:, 2] > FLOOR_LOW) & (fixed_all[:, 2] < FLOOR_HIGH)
                                          & (flat > 0.9) & (flat < 3.0)))
        why = self.block.check(dist, floor, in_path) if len(raw) else "camera blind (no points with depth)"
        self.blocked(msg.header, why)
        if why:
            # mark nothing, and restart the 3-of-4 count so the frames around it cannot add up
            self.covered_frames += 1
            self.persist.history.clear()
            self.pub.publish(point_cloud2.create_cloud_xyz32(msg.header, raw[:0]))
            self.clear_pub.publish(point_cloud2.create_cloud_xyz32(msg.header, raw))
            return
        use = (d2 < self.max_range ** 2) & (d2 >= self.min_range ** 2)
        pts = raw[use]
        if t is None:
            self.pub.publish(point_cloud2.create_cloud_xyz32(msg.header, pts))
            self.clear_pub.publish(point_cloud2.create_cloud_xyz32(msg.header, raw))
            return
        fixed = fixed_all[use]
        high = (fixed[:, 2] >= self.min_z) & (fixed[:, 2] <= self.max_z)
        keep = self.persist.keep(fixed[high])
        out = pts[high][keep]
        now = time.monotonic()
        self.memory.note(voxel_keys(fixed[high][keep], self.persist.voxel), now)
        optical = "optical" in msg.header.frame_id   # Z out of the lens (the D455 driver); else X forward
        ends = np.zeros((0, 3), np.float32)
        if now - self.last_clear >= CLEAR_EVERY:
            self.last_clear = now
            ends = self.memory.clearing_points(
                org, now, in_view=lambda c: in_camera_view((c - org) @ rot, optical, self.min_range, self.max_range))
        self.cleared += len(ends)
        self.clear_pub.publish(point_cloud2.create_cloud_xyz32(
            msg.header, np.vstack([raw, (ends - org) @ rot]) if len(ends) else raw))
        self.frames += 1
        self.seen += int(high.sum())
        self.passed += len(out)
        self.pub.publish(point_cloud2.create_cloud_xyz32(msg.header, out))


def main():
    rclpy.init(args=["--ros-args", "-p", f"use_sim_time:={SIM_TIME}"])
    try:
        rclpy.spin(CameraPersist())
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C / launch stopping it
        pass


if __name__ == "__main__":
    main()
