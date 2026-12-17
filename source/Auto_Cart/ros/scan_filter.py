#!/usr/bin/env python3
"""Clean up the four corner lidar scans so they look like the real RPLIDAR A2M12s.

For each /scan_<corner> this publishes /scan_<corner>/filtered, where
  - the angular step is thinned to the A2M12's 0.225 deg if the input is finer
  - readings outside the A2M12 range (0.2 m to 12 m) are dropped
  - readings that land inside the cart's own outline are dropped: each corner lidar
    sees its caster, the drive wheels and the other casters under the deck
Dropped readings become inf, which ROS tools read as "nothing seen in this direction".

It also publishes /scan: the four filtered scans merged into one 360 deg scan around base_link,
which is what the mapping (SLAM) and navigation tools expect. Directions with no return are sent as
NO_RETURN (just past 12 m), so they count as open floor (see below).
Nothing here is sim-specific, so the same node runs on the real cart.

Run (sim playing):  ~/Auto_Cart/tools/ros2.sh python3 ~/Auto_Cart/ros/scan_filter.py
"""
import os
from pathlib import Path

import numpy as np
try:
    from scipy.spatial import cKDTree   # nearest-neighbour search for the crosstalk check
except ImportError:                     # no scipy: brute force below (same result, much slower near walls)
    cKDTree = None
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

CORNERS = ["front_left", "front_right", "rear_left", "rear_right"]
# Per-lidar masks: directions where the lidar sees the cart itself (made by tools/make_lidar_masks.py). Optional.
MASK_FILE = Path(__file__).resolve().parent / "config/lidar_masks.yaml"
RANGE_MIN = 0.2              # m, A2M12 datasheet
RANGE_MAX = 12.0             # m, A2M12 datasheet
STEP = np.radians(0.225)     # A2M12 angular resolution
# Self-filter in base_link: chassis mesh is +-0.767 x +-0.386 m. The box reaches 2 cm past the safety outline in
# ros/config/nav2.yaml (collision monitor footprint +-0.82 x +-0.44): on the real cart the lidars saw parts of the cart
# itself (rear-left lidar mount, x -0.76, y 0.36-0.44) inside that outline, and 4+ points inside it freeze all motion.
# Something closer than 2 cm to the outline is not seen; anything further out still slows/stops the cart.
BOX_X = 0.84
BOX_Y = 0.50  # 0.46 until 2026-12-06: the real cart has a part on its right side (x ~-0.4) out to y -0.49,
              # seen every few scans; it blocked turning. Objects closer than 8 cm to the sides are not seen; the
              # collision monitor's outline (cart + 15 cm, y 0.57) still catches anything from 8 to 15 cm out.
# Real cart only (CART_REAL=1): lidar crosstalk. The four lidars spin side by side, and one lidar's laser is sometimes
# caught by another's receiver: streaks of fake points along the cart's sides, ~4% of scans, worst for front-left
# (left side) and rear-right (right side). Covering one lidar changed what the others saw (cover test 2026-12-06).
# Two of them stopped the cart. So a point near the cart (within CROSSTALK_BAND of the self-box) only counts if it is
# confirmed: another lidar sees something within CONFIRM_DIST of it, or the same lidar saw something there in its
# previous scan. A real object is seen by both lidars on that side, or again 0.1 s later; a crosstalk streak is neither.
# Costs at most one scan (0.1 s) for an object only one lidar can see. Points farther out are not touched.
REAL = os.environ.get("CART_REAL") == "1"
CROSSTALK_BAND = 0.6         # m past the self-box
CONFIRM_DIST = 0.10          # m (cart at 0.3 m/s moves 3 cm per scan)
MERGE_MAX_AGE = 0.3          # s, only merge corner scans this close together in time
# In the merged scan, a direction where no lidar got a return within RANGE_MAX is reported as NO_RETURN
# instead of inf. SLAM and Nav2 treat a reading beyond their max range as "free space up to the max range,
# no obstacle", so open floor gets mapped. With inf they leave it unknown, and big open halls never fill in.
NO_RETURN = RANGE_MAX + 1.0


class ScanFilter(Node):
    def __init__(self):
        super().__init__("scan_filter")
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.mounts = {}
        self.pubs = {}
        self.latest = {}  # corner -> (stamp in s, Nx2 points in base_link)
        self.near = {}    # corner -> (stamp in s, Nx2 near points before the crosstalk check): for confirming
        self.crosstalk_dropped = 0
        self.last_merge = 0.0
        self.masks = {}
        if MASK_FILE.exists():
            self.masks = {c: v for c, v in (yaml.safe_load(MASK_FILE.read_text()) or {}).items() if v}
            self.get_logger().info(f"lidar masks from {MASK_FILE.name}: "
                                   + ", ".join(f"{c} {len(v)}" for c, v in self.masks.items()))
        self.merged_pub = self.create_publisher(LaserScan, "scan", 10)
        for c in CORNERS:
            self.pubs[c] = self.create_publisher(LaserScan, f"scan_{c}/filtered", 10)
            self.create_subscription(LaserScan, f"scan_{c}", lambda m, c=c: self.on_scan(c, m),
                                     qos_profile_sensor_data)
        self.get_logger().info("Filtering " + ", ".join(f"/scan_{c}" for c in CORNERS))

    def mount(self, frame):
        """Where the lidar sits on the cart, from TF, looked up once: 2x2 rotation in the floor plane and offset."""
        if frame not in self.mounts:
            t = self.tf.lookup_transform("base_link", frame, rclpy.time.Time())
            x, y, z, w = (t.transform.rotation.x, t.transform.rotation.y,
                          t.transform.rotation.z, t.transform.rotation.w)
            rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w)],
                            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z)]])
            self.mounts[frame] = (rot, np.array([t.transform.translation.x, t.transform.translation.y]))
            self.get_logger().info(f"{frame} mounted at {self.mounts[frame][1].round(3)}")
        return self.mounts[frame]

    def on_scan(self, corner, msg):
        try:
            rot, offset = self.mount(msg.header.frame_id)
        except Exception as e:  # TF not received yet
            self.get_logger().warn(f"waiting for TF of {msg.header.frame_id}: {e}", throttle_duration_sec=2.0)
            return

        r = np.asarray(msg.ranges, dtype=np.float32)
        k = max(1, int(round(STEP / msg.angle_increment))) if msg.angle_increment > 0 else 1
        r = r[::k]
        inc = msg.angle_increment * k
        a = msg.angle_min + np.arange(len(r)) * inc

        with np.errstate(invalid="ignore"):
            pts = (rot @ np.vstack((r * np.cos(a), r * np.sin(a)))).T + offset
            inside = (np.abs(pts[:, 0]) < BOX_X) & (np.abs(pts[:, 1]) < BOX_Y)
            bad = ~np.isfinite(r) | (r < RANGE_MIN) | (r > RANGE_MAX) | inside
            deg = np.mod(np.degrees(a), 360.0)
            for lo, hi, cut in self.masks.get(corner, []):
                in_sector = ((deg >= lo) & (deg <= hi)) | ((deg + 360 >= lo) & (deg + 360 <= hi)) \
                    | ((deg - 360 >= lo) & (deg - 360 <= hi))
                bad |= in_sector & (r < cut)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if REAL:
            bad |= self.crosstalk(corner, stamp, pts, bad)
        r[bad] = np.inf
        self.latest[corner] = (stamp, pts[~bad])

        msg.ranges = r.tolist()
        if len(msg.intensities):
            msg.intensities = np.asarray(msg.intensities, dtype=np.float32)[::k][:len(r)].tolist()
        msg.angle_increment = inc
        msg.angle_max = msg.angle_min + (len(r) - 1) * inc
        msg.time_increment *= k
        msg.range_min, msg.range_max = RANGE_MIN, RANGE_MAX
        self.pubs[corner].publish(msg)
        # Merge on whichever lidar reports (not only the first corner, so one dead lidar is reported, not silent),
        # at most about once per rotation.
        if stamp - self.last_merge >= 0.07:
            self.publish_merged(msg.header.stamp, stamp, inc, msg.scan_time)

    def crosstalk(self, corner, stamp, pts, bad):
        """Mask of near points that nothing confirms (see CROSSTALK_BAND)."""
        with np.errstate(invalid="ignore"):
            near = ~bad & (np.abs(pts[:, 0]) < BOX_X + CROSSTALK_BAND) & (np.abs(pts[:, 1]) < BOX_Y + CROSSTALK_BAND)
        idx = np.nonzero(near)[0]
        refs = [p for c, (t, p) in self.near.items() if abs(stamp - t) <= MERGE_MAX_AGE and len(p)]
        self.near[corner] = (stamp, pts[idx])  # this scan's near points, for the next check (any lidar)
        drop = np.zeros(len(pts), dtype=bool)
        if not len(idx):
            return drop
        # refs: the other lidars' latest near points, and this lidar's previous scan (self.near[corner] before the
        # update above: it is in refs when it is fresh)
        if refs:
            ref = np.vstack(refs)
            if cKDTree is not None:
                # nearest reference point from a KD-tree: the same points as all pairwise distances (checked on
                # recorded and synthetic scans), but the pairwise version builds a near x ref matrix: with walls or
                # people close (thousands of near points per side) that cost tens of ms per scan on the Jetson
                d, _ = cKDTree(ref).query(pts[idx], k=1, distance_upper_bound=CONFIRM_DIST)
                confirmed = d < CONFIRM_DIST
            else:
                d2 = ((pts[idx, None, :] - ref[None, :, :]) ** 2).sum(axis=2)
                confirmed = d2.min(axis=1) < CONFIRM_DIST ** 2
        else:
            confirmed = np.zeros(len(idx), dtype=bool)
        drop[idx[~confirmed]] = True
        n = int((~confirmed).sum())
        if n:
            self.crosstalk_dropped += n
            self.get_logger().info(f"{corner}: dropped {n} unconfirmed point(s) near the cart (crosstalk?); "
                                   f"{self.crosstalk_dropped} so far", throttle_duration_sec=5.0)
        return drop

    def publish_merged(self, header_stamp, now, inc, scan_time):
        fresh = [p for t, p in self.latest.values() if now - t <= MERGE_MAX_AGE]
        if len(fresh) < len(CORNERS):
            # Never merge with a lidar missing: its quarter would look like open floor (NO_RETURN) to SLAM and Nav2.
            stale = [c for c in CORNERS if c not in self.latest or now - self.latest[c][0] > MERGE_MAX_AGE]
            self.get_logger().warn(f"no merged /scan: no fresh data from {', '.join(stale)}",
                                   throttle_duration_sec=5.0)
            return
        self.last_merge = now
        pts = np.vstack(fresh)
        n = int(round(2 * np.pi / inc))
        ranges = np.full(n, np.inf, dtype=np.float32)
        if len(pts):
            d = np.hypot(pts[:, 0], pts[:, 1])
            idx = np.rint((np.arctan2(pts[:, 1], pts[:, 0]) + np.pi) / inc).astype(int) % n
            np.minimum.at(ranges, idx, d.astype(np.float32))  # nearest point per direction wins
        out = LaserScan()
        out.header.stamp = header_stamp
        out.header.frame_id = "base_link"
        out.angle_min = -np.pi
        out.angle_increment = 2 * np.pi / n
        out.angle_max = out.angle_min + (n - 1) * out.angle_increment
        out.scan_time = scan_time
        out.range_min = float(min(BOX_X, BOX_Y))
        ranges[~np.isfinite(ranges)] = NO_RETURN
        out.range_max = NO_RETURN + float(np.hypot(BOX_X, BOX_Y))
        out.ranges = ranges.tolist()
        self.merged_pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanFilter())
    except KeyboardInterrupt:  # Ctrl+C
        pass


if __name__ == "__main__":
    main()
