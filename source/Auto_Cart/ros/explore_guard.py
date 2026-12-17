#!/usr/bin/env python3
"""Exploration watchdog for the REAL cart (started by ros/explore_ctl.py next to explore.py).

Once a second it logs the closest lidar point (/scan) and costmap-memory point (/costmap_points) to the cart's
outline, the odometry speed and the CPU load.

PAUSE: while the cart moves, a point closer than STOP_D to the outline, on the side the cart is moving toward, in
PERSIST consecutive different scans: the motors are held off (/cart_hold true: cart_base disables them and ignores
cmd_vel), explore.py and cart_base keep running. When that zone has been empty for CLEAR_S, the hold is released and
exploration continues. People walking past behind or beside the cart (the cart moving away from them) don't count.
  zone, from the cart's motion when it tripped:  forward -> front half (x > 0), reverse -> rear half (x < 0),
  turning left (w > 0) -> front-left and rear-right quadrants, turning right -> front-right and rear-left
HARD STOP (kill explore, cart_base sends D on exit; nothing re-enables by itself): more than MAX_TRIPS pauses in
TRIP_WINDOW s, or a point closer than HARD_D to the outline while moving (PERSIST scans, any side).
State and reasons go to run/explore.state, so the UI shows "Paused: someone close (x, y)" or "Stopped: watchdog ...".
Exits when explore.py has ended.
"""
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import explore_ctl  # noqa: E402

STOP_D = 0.10             # m from the cart outline: pause
HARD_D = 0.03             # m: hard stop
FRONT, HALF = 0.80, 0.42  # cart outline, m from its center
PERSIST = 2               # consecutive different scans
CLEAR_S = 3.0             # s the zone must stay empty before the hold is released
MAX_TRIPS, TRIP_WINDOW = 5, 60.0
V_MOVE, W_MOVE = 0.02, 0.05


def outline_dist(xy):
    return np.hypot(np.maximum(np.abs(xy[:, 0]) - FRONT, 0), np.maximum(np.abs(xy[:, 1]) - HALF, 0))


def toward(xy, v, w):
    """Mask of points on the side(s) the cart is moving toward (see the module doc)."""
    x, y = xy[:, 0], xy[:, 1]
    m = np.zeros(len(xy), dtype=bool)
    if v > V_MOVE:
        m |= x > 0
    if v < -V_MOVE:
        m |= x < 0
    if w > W_MOVE:
        m |= ((x > 0) & (y > 0)) | ((x < 0) & (y < 0))
    if w < -W_MOVE:
        m |= ((x > 0) & (y < 0)) | ((x < 0) & (y > 0))
    return m


def closest(xy, mask=None):
    """(distance to the outline, (x, y)) of the closest point (within mask), or (9, None)."""
    if mask is not None:
        xy = xy[mask]
    if len(xy) == 0:
        return 9.0, None
    d = outline_dist(xy)
    i = int(d.argmin())
    return float(d[i]), (round(float(xy[i, 0]), 2), round(float(xy[i, 1]), 2))


class Guard:
    """The decision logic, without ROS (so it can be tested offline). step() once per new scan."""

    def __init__(self, log=print):
        self.log = log
        self.close_scans = 0
        self.hard_scans = 0
        self.paused = None          # (v, w) the cart had when it tripped, while paused
        self.clear_since = None
        self.trips = []

    def step(self, xy, v, w, now):
        """xy: Nx2 obstacle points in base_link. Returns 'pause', 'resume', 'hard' or None."""
        moving = abs(v) > V_MOVE or abs(w) > W_MOVE
        if self.paused is None:
            dh, ph = closest(xy)
            self.hard_scans = self.hard_scans + 1 if moving and dh < HARD_D else 0
            if self.hard_scans >= PERSIST:
                self.why = f"point {dh:.2f} m from the cart at {ph} while moving (v {v:+.2f} w {w:+.2f})"
                return "hard"
            dz, pz = closest(xy, toward(xy, v, w)) if moving else (9.0, None)
            self.close_scans = self.close_scans + 1 if dz < STOP_D else 0
            if self.close_scans >= PERSIST:
                self.trips = [t for t in self.trips if now - t < TRIP_WINDOW] + [now]
                if len(self.trips) > MAX_TRIPS:
                    self.why = (f"{len(self.trips)} pauses in {TRIP_WINDOW:.0f} s, last: point {dz:.2f} m from "
                                f"the cart at {pz}")
                    return "hard"
                self.paused, self.clear_since, self.close_scans = (v, w), None, 0
                self.why = f"someone close {pz} ({dz:.2f} m from the cart), moving v {v:+.2f} w {w:+.2f}"
                return "pause"
            return None
        dz, pz = closest(xy, toward(xy, *self.paused))
        if dz < STOP_D:
            self.clear_since = None
            self.why = f"someone close {pz} ({dz:.2f} m from the cart)"
            return None
        if self.clear_since is None:
            self.clear_since = now
        if now - self.clear_since >= CLEAR_S:
            self.paused = None
            return "resume"
        return None


def main():
    rclpy.init()
    n = rclpy.create_node("explore_guard")
    buf = Buffer()
    TransformListener(buf, n)
    st = {"scan": None, "mem": None, "odom": None}
    n.create_subscription(LaserScan, "/scan", lambda m: st.__setitem__("scan", m), qos_profile_sensor_data)
    n.create_subscription(PointCloud2, "/costmap_points", lambda m: st.__setitem__("mem", m), 5)
    n.create_subscription(Odometry, "/odom", lambda m: st.__setitem__("odom", m), qos_profile_sensor_data)
    hold_pub = n.create_publisher(Bool, "/cart_hold", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def hold(on):
        hold_pub.publish(Bool(data=on))

    hold(False)
    guard = Guard()
    print("watchdog running", flush=True)
    nxt, last_log, last_stamp, seen_explore = time.time(), 0.0, None, time.time()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.02)
            if time.time() < nxt:
                continue
            nxt = time.time() + 0.05
            if explore_ctl.find("explore"):
                seen_explore = time.time()
            elif time.time() - seen_explore > 10:
                print("explore.py has ended: watchdog exits", flush=True)
                break
            m = st["scan"]
            if m is None or st["odom"] is None:
                continue
            r = np.array(m.ranges)
            a = m.angle_min + m.angle_increment * np.arange(len(r))
            f = np.isfinite(r) & (r < 3)
            xy = np.column_stack([r[f] * np.cos(a[f]), r[f] * np.sin(a[f])])
            if st["mem"] is not None:
                try:
                    t = buf.lookup_transform("base_link", st["mem"].header.frame_id, rclpy.time.Time()).transform
                    p = point_cloud2.read_points_numpy(st["mem"], field_names=("x", "y"), skip_nans=True)
                    p = p.reshape(-1, 2).astype(float)
                    th = 2 * np.arctan2(t.rotation.z, t.rotation.w)
                    c, s = np.cos(th), np.sin(th)
                    xy = np.vstack([xy, p @ np.array([[c, s], [-s, c]]) + [t.translation.x, t.translation.y]])
                except Exception:
                    pass
            tw = st["odom"].twist.twist
            v, w = tw.linear.x, tw.angular.z
            if time.time() - last_log >= 1.0:
                last_log = time.time()
                d, p = closest(xy)
                print(f'{time.strftime("%H:%M:%S")} v {v:+.2f} w {w:+.2f} | min {d:.2f} at {p} | '
                      f'{"PAUSED | " if guard.paused else ""}load {os.getloadavg()[0]:.1f}', flush=True)
            stamp = (m.header.stamp.sec, m.header.stamp.nanosec)
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            event = guard.step(xy, v, w, time.time())
            if event == "pause":
                hold(True)
                print("PAUSE:", guard.why, flush=True)
                explore_ctl.write_state(paused=True, pause_reason=guard.why, paused_at=time.time())
            elif event == "resume":
                hold(False)
                print("RESUME: the zone has been clear for", CLEAR_S, "s", flush=True)
                explore_ctl.write_state(paused=False, pause_reason="")
            elif event == "hard":
                hold(True)
                print("HARD STOP:", guard.why, flush=True)
                explore_ctl.write_state(state="stopped", reason="watchdog: " + guard.why, stopped=time.time(),
                                        paused=False, pause_reason="")
                explore_ctl.stop("watchdog: " + guard.why, hard=True)
                break
    finally:
        if guard.paused is not None and explore_ctl.find("base"):
            hold(False)   # explore ended while paused: leave cart_base usable (it is disabled, nothing moves)
        explore_ctl.write_state(paused=False, pause_reason="")
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
