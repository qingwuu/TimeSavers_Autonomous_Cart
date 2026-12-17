#!/usr/bin/env python3
"""Let the cart map an unknown area by itself (frontier exploration).

A "frontier" is free floor on the map that borders unknown space. Loop:
  1. read the map SLAM is building
  2. find the frontiers, group neighbouring frontier cells, drop tiny groups and ones too close to walls
  3. pick the best group (big and near) and send the cart there with Nav2
  4. when it arrives, fails, or takes too long, go back to 1
Stops when no reachable frontier is left (or after --max-hours), or early with a "STOPPED: ..." line when the cart
is stuck (a goal failed with the cart not moved: "stuck: obstacle at (x, y) ... (camera)") or every frontier left is
near a failed goal ("all frontiers blacklisted"); ros/explore_ctl.py shows that line as the reason. Then saves the map by itself as
maps/<name>.yaml + .pgm and asks Isaac to stop the sim (tools/isaac_autostop.py must be running in Isaac's
Script Editor for that part). So you can start it and walk away.

Needs running: Isaac (playing), scan_filter.py, SLAM (ros/config/slam.yaml) and Nav2 *without* AMCL
(nav2_bringup navigation_launch.py). Run:
  ~/Auto_Cart/tools/ros2.sh python3 /users/4/mkhit002/Auto_Cart/ros/explore.py --name warehouse_auto2
  ... --max-hours 3      give up after this long (real time) and save what is mapped so far
  ... --no-stop          save the map but leave Isaac playing
An existing map with the same name is never overwritten: a number is added (warehouse_auto2_2).
"""
import argparse
import math
import os
import subprocess
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

SIM_TIME = "false" if __import__("os").environ.get("CART_REAL") == "1" else "true"  # real cart: CART_REAL=1

MIN_FRONTIER = 0.5      # m, ignore frontier groups shorter than this
WALL_CLEARANCE = 0.95   # m, frontier cells closer than this to a wall are not used as goals (room to turn: corner 0.9 m)
SIZE_WEIGHT = 0.5       # how much a long frontier is preferred over a near one
GOAL_TIMEOUT = 120.0    # s real time per goal before giving up on it
BLACKLIST_RADIUS = 1.0  # m, after a goal fails, ignore frontiers this close to it
CLOSE_ENOUGH = 1.0      # m, an exploration goal counts as reached this close (no slow, precise parking)
PULL_IN = 2.0           # m, how far a goal may be moved in from its frontier to get clear of walls / map edge
QUICK_FAIL = 3.0        # s, a goal that fails faster than this was not really tried (Nav2 busy): retry, don't skip
QUICK_RETRIES = 2       # retries of such a goal before giving up on it
SEEN_RADIUS = 0.3       # m, a goal is done once no unknown cell is left this close to it
ESCAPE_DIST = 0.35      # m, the escape move: straight forward (or back) this far, then try the goal again
ESCAPE_SPEED = 0.1      # m/s
ESCAPE_GAP = 0.15       # m, the escape move keeps at least this between the cart and anything in its lane
# Reversing is blind to anything above the lidars (the camera looks forward): on 2026-12-06 an escape back-up and
# the turn after it put the cart's back-left corner into a table top. Only for the sim until the rear is covered.
# (Since 2026-12-07 the real cart may back up in the escape move too, but only over floor the front camera has seen
# this run, with nothing remembered there: see REVERSE_OUT and camera_view().)
ESCAPE_REVERSE = os.environ.get("CART_REAL") != "1"
# real cart: ask bt_navigator for this tree by name on every goal. It retries the controller's TF_ERROR (a late
# map->odom on the busy Jetson ended whole trips); bt_navigator loads a tree only when the name changes, so naming it
# makes it live in a stack started before it existed (the old name is a link to it)
BT_XML = (os.path.join(os.path.dirname(os.path.abspath(__file__)), "config", "bt", "navigate_to_pose_real.xml")
          if os.environ.get("CART_REAL") == "1" else "")
STALL_TIME = 15.0       # s without STALL_DIST (or 0.1 rad of turning) of progress (and not held by the watchdog): give up on the goal early
STALL_DIST = 0.05       # m
PAUSE_RETRIES = 10      # retries of a goal that failed while the watchdog or the camera held the cart
PASS_HALF = 0.45        # m, half the gap the cart needs to drive through (cart half width 0.42)
CORRIDOR_HALF = 0.5     # m, a corridor at least twice this wide gets goals on its centre line (see frontiers())
# Turning on the spot: the corners sweep a circle of radius ~0.90 m; speed_zones checks the outline + 10 cm and the
# real collision monitor the outline + 15 cm (octagon, ~1.05 m out at its corners). With less room than TURN_RADIUS
# all round, the cart cannot turn around (2026-12-06: it turned 80 deg in a 2.1 m corridor and was blocked).
TURN_RADIUS = 1.08      # m, clearance needed all round to turn on the spot
TURN_SKIP_MOVE = 1.0    # m, a goal skipped for want of turning room is tried again once the cart has moved this far
ALIGN_LIMIT = 0.785     # rad, Nav2's controller turns on the spot first when the path is more than this off the heading
TURN_SEARCH = 10.0      # m, how far ahead (straight) to look for a spot with room to turn
# Backing out (Levon, 2026-12-07: "it should backed up now"): when the cart has no room to turn and no spot ahead to
# turn in (a dead-end nook it drove into), it reverses slowly along the exact trail it drove in on, at most
# REVERSE_MAX m, and stops at the first trail point with room to turn. Reversing is blind above the lidars, but this
# trail was just driven forward (the camera saw it, and the costmap remembers what it saw); the commands still go
# through speed_zones and the collision monitor. Nowhere else reverses (escape move, Nav2 BT: forward only).
# CART_NO_REVERSE_OUT=1 turns it off.
REVERSE_OUT = os.environ.get("CART_NO_REVERSE_OUT") != "1"
REVERSE_MAX = 3.0       # m along the trail
REVERSE_SPEED = 0.1     # m/s
REVERSE_TURN = 0.3      # rad/s, cap while reversing
REVERSE_LOOK = 0.5      # m, lookahead (behind) along the trail
REVERSE_OFF = 0.25      # m, abort when this far off the trail
TRAIL_STEP = 0.1        # m between recorded trail points
# Camera-seen floor (Levon, 2026-12-07): reversing is allowed only over floor the front camera has looked at during
# this run (a high obstacle there would have been seen; low ones the lidars see). Each time the cart moves 0.1 m or
# turns 0.2 rad, the camera's view (CAM_FOV each side, CAM_NEAR - CAM_RANGE m ahead of the lens, stopped by walls on
# the SLAM map) is added to a set of 5 cm cells. A reverse needs the whole swept outline (+ SEEN_MARGIN) in it.
CAM_X = 0.7741          # m, camera ahead of base_link (ros/config/camera_mount_real.yaml)
CAM_FOV = math.radians(38)   # half of the D455's 87 deg, less a margin
CAM_NEAR, CAM_RANGE = 0.4, 3.0
SEEN_CELL = 0.05
SEEN_MARGIN = 0.05
UNSEEN_OK = 3           # cells; the outline margin's corner cells line up with no camera view or trail exactly
# Only while the camera really looks (real cart, 2026-12-07): no view is added while ros/camera_persist.py reports
# the view blocked (/camera/blocked: lens covered, something right at it, floor hidden), for CAM_CLEAR_FOR s after,
# while speed_zones holds the cart for the camera (/speed_zones/stop_reason), or when no camera frame came for
# CAM_STALE s (also before the first one: no camera, no seen floor, so no reversing).
CAM_GATE = os.environ.get("CART_REAL") == "1"
CAM_STALE = 2.0
CAM_CLEAR_FOR = 1.0
TRAIL_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "run", "explore_trail.json")
SEEN_FILE = os.path.join(os.path.dirname(TRAIL_FILE), "explore_seen.npz")
# Where the cart has been and which alleys it left alone, kept across Starts on the same SLAM map (Reset or a stack
# restart starts over). A frontier whose goal lies within CLOSE_ENOUGH of a spot the cart has already stood on is
# done: the lidars looked from there and still cannot see it (behind clutter, too thin, under a table). Without this
# every Start forgot it and drove back to the same corners (runs 0023 / 0032, 2026-12-07).
MEMORY_FILE = os.path.join(os.path.dirname(TRAIL_FILE), "explore_memory.json")
VISIT_CELL = 0.25       # m, grid of the visited spots
FAIL_LIMIT = 2          # failures before a goal's area is skipped (one failure can be a Nav2 / TF hiccup on the
                        # busy Jetson: run 0032 lost 5 goals to "transform data too old")
FAIL_PENALTY = 4.0      # m added to the cost of a goal that failed once, so others come first
SLAM_SESSION = ""
ALLEY_DEPTH = 1.5       # m, a goal this far past the last spot with room to turn, in a known dead end, is cut short
BEHIND_PENALTY = 3.0    # m added to a frontier's cost when it is behind the cart and the cart has no room to turn
STUCK_MOVE = 0.05       # m, a goal that failed with the cart moved less than this: the cart is stuck, not the goal
FOOT_X, FOOT_Y = 0.80, 0.42   # m, half length / half width of the cart outline (base_link at its centre)
STUCK_SEARCH = 1.0      # m, how far outside the outline to look for the obstacle that holds the cart
# Nav2's planner (NavFn) treats every global-costmap cell of cost >= 253 (99 in the published grid: within the
# cart's inscribed radius of an obstacle, or on one) as a wall. With the cart's centre on such a cell no path leaves
# it, so EVERY goal fails "no path". Run explore_20261207_0108: a speck in the SLAM map 0.21 m from the centre (the
# cart had been pushed by hand onto where someone stood while the map was made; the cells under the cart can never
# be seen again to clear them): 14 frontiers "blacklisted" in 12 s, the cart never moved.
START_BLOCKED = 99      # published global costmap value at the cart's centre from which the planner cannot start
START_ESCAPES = 3       # short straight moves (ESCAPE_DIST each) tried per run to get the centre off such cells (0108: 2 needed)


class Explorer(BasicNavigator):
    def __init__(self):
        super().__init__("explorer")
        self.grid = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "grid", m), qos)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.blacklist = []     # goals that failed: frontiers near them are skipped
        # goals skipped for now because the way there starts with a turn the cart has no room for here: (x, y),
        # with where the cart was (cleared once it has moved TURN_SKIP_MOVE m: from elsewhere the turn may fit)
        self.turn_skip, self.turn_skip_at, self.turn_skip_why = [], None, ""
        self.seen_spots = []    # frontiers right under the cart: nothing more to see there, skipped for good
        self.skipped_blacklisted = 0   # frontier groups the last frontiers() call skipped because of self.blacklist
        # goals cut short at the last spot with room to turn, whose frontier lay deeper in a dead-end alley (entering
        # it would need reversing to get out): skipped later, and counted in the final message
        self.alley_spots = []
        self.skipped_alley = 0
        self.no_turn = False    # last go(): the path starts behind the cart, it cannot turn here and no spot ahead can
        self.cut = False        # last go(): the goal was cut short before a dead-end alley
        self.path_xy = None     # last path from the planner (N x 2, map frame)
        self._clear = (None, None)
        # where the cart drove (map frame), for backing out of a nook along its own trail; kept in a file so a new
        # run started right after a stop can still back out (only used if the cart has not moved since)
        global SLAM_SESSION
        SLAM_SESSION = slam_session()
        self.trail = load_trail(TRAIL_FILE)
        self.seen = load_seen(SEEN_FILE)
        # the floor the cart drove over in the run this trail is from is seen too (the body rule in note_trail
        # only marks it while driving, so a run started where the last one got stuck would refuse to back out)
        for k in range(1, len(self.trail)):
            (tx0, ty0), (tx1, ty1) = self.trail[k - 1], self.trail[k]
            self.seen.update(outline_cells(tx1, ty1, math.atan2(ty1 - ty0, tx1 - tx0)))
        self.visited, alleys = load_memory(MEMORY_FILE)
        self.alley_spots.extend(alleys)
        self.failed = []        # goals that failed once (FAIL_LIMIT)
        # the global costmap (map frame), to tell "no path from where the cart stands" from "no path to the goal"
        self.gcost = None
        self.create_subscription(OccupancyGrid, "global_costmap/costmap", lambda m: setattr(self, "gcost", m), qos)
        self.start_escapes = 0
        self.turn_backed = False   # backed out once already for the goals in turn_skip (see run())
        # goals that failed "no path" since the cart last moved: when every frontier fails like that, the stop
        # names the planner, not "all frontiers blacklisted"
        self.nopath_goals, self.nopath_at = [], None
        self.memory_saved = time.monotonic()
        self.view_pose = None
        self.seen_saved = time.monotonic()
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 1)
        # each layer of the local costmap (odom frame), to name what holds the cart when it is stuck
        self.layers = {}
        layer_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=ReliabilityPolicy.RELIABLE)
        for topic, name in (("local_costmap/obstacle_layer", "lidar"), ("local_costmap/camera_layer", "camera")):
            self.create_subscription(OccupancyGrid, topic,
                                     lambda m, name=name: self.layers.__setitem__(name, m), layer_qos)
        # the watchdog (ros/explore_guard.py) holds the motors while someone is close: Nav2 may give up on the goal
        # meanwhile, which is not the goal's fault (see run())
        from std_msgs.msg import Bool
        self.hold = False
        self.hold_seen = -1.0   # monotonic time the hold was last on
        self.create_subscription(Bool, "/cart_hold", self.on_hold,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.no_path = False
        self.stalled = False
        # latest merged scan, to tell which way (front or back) has room for the escape move
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        self.scan = None
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        # is the camera really looking? (see CAM_GATE)
        from std_msgs.msg import String
        self.sight = CameraSight()
        self.create_subscription(String, "/camera/blocked", lambda m: self.sight.frame(time.monotonic(), m.data), 10)
        self.cam_hold_seen = -1.0   # monotonic time speed_zones last held the cart for the camera
        self.create_subscription(String, "/speed_zones/stop_reason", lambda m: self.on_stop_reason(m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def robot_xy(self):
        t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform.translation
        return t.x, t.y

    def robot_pose(self):
        t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def frontiers(self):
        """Return a list of (goal_x, goal_y, length_m, frontier_x, frontier_y) for each usable frontier group."""
        m = self.grid
        g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        free, unknown, occupied = (g >= 0) & (g < 50), g < 0, g >= 50

        # free cells with an unknown 4-neighbour
        near_unknown = np.zeros_like(free)
        near_unknown[1:, :] |= unknown[:-1, :]
        near_unknown[:-1, :] |= unknown[1:, :]
        near_unknown[:, 1:] |= unknown[:, :-1]
        near_unknown[:, :-1] |= unknown[:, 1:]
        # the map edge counts as unknown too: free cells there mean the map can still grow that way
        near_unknown[0, :] = near_unknown[-1, :] = True
        near_unknown[:, 0] = near_unknown[:, -1] = True
        frontier = free & near_unknown

        # keep goals away from walls: grow the occupied cells by WALL_CLEARANCE
        r = int(math.ceil(WALL_CLEARANCE / res))
        blocked = np.zeros_like(occupied)
        ys, xs = np.nonzero(occupied)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    yy, xx = ys + dy, xs + dx
                    ok = (yy >= 0) & (yy < g.shape[0]) & (xx >= 0) & (xx < g.shape[1])
                    blocked[yy[ok], xx[ok]] = True
        # and away from the map edge: Nav2's costmap can lag behind the growing map, so an edge goal can be "off the map"
        blocked[:r, :] = blocked[-r:, :] = True
        blocked[:, :r] = blocked[:, -r:] = True

        # only goals the cart can drive to over known free floor: flood fill from the cart through free cells
        # that are at least PASS_HALF from a wall (so a frontier seen through a gap or past a wall is skipped)
        reach = self.reachable(free, occupied, res, ox, oy)
        goal_ys, goal_xs = np.nonzero(free & ~blocked & reach)
        # fallback for corridors narrower than 2 * WALL_CLEARANCE (the 1.6 m passage had no goal cell at all):
        # cells on the corridor's centre line (distance to the nearest wall a local maximum) at least CORRIDOR_HALF
        # from walls; made only when a frontier has no WALL_CLEARANCE cell near it
        ridge = None
        self.skipped_blacklisted = 0
        self.skipped_alley = 0

        # group touching frontier cells (8-neighbours)
        seen = np.zeros_like(frontier)
        out = []
        for y0, x0 in zip(*np.nonzero(frontier)):
            if seen[y0, x0]:
                continue
            group, queue = [], deque([(y0, x0)])
            seen[y0, x0] = True
            while queue:
                y, x = queue.popleft()
                group.append((y, x))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        yy, xx = y + dy, x + dx
                        if 0 <= yy < g.shape[0] and 0 <= xx < g.shape[1] and frontier[yy, xx] and not seen[yy, xx]:
                            seen[yy, xx] = True
                            queue.append((yy, xx))
            if len(group) * res < MIN_FRONTIER:
                continue
            # goal: the free cell clear of walls and the map edge that is nearest the middle of the group,
            # within PULL_IN (frontiers along the map edge have no usable cell of their own)
            cy, cx = np.mean(group, axis=0)
            d2 = (goal_ys - cy) ** 2 + (goal_xs - cx) ** 2
            if len(d2) and d2.min() <= (PULL_IN / res) ** 2:
                i = int(np.argmin(d2))
                y, x = goal_ys[i], goal_xs[i]
            else:
                if ridge is None:
                    ridge = np.nonzero(corridor_centre(free, occupied, res) & reach)
                d2 = (ridge[0] - cy) ** 2 + (ridge[1] - cx) ** 2
                if not len(d2) or d2.min() > (PULL_IN / res) ** 2:
                    continue
                i = int(np.argmin(d2))
                y, x = ridge[0][i], ridge[1][i]
            gx, gy = ox + (x + 0.5) * res, oy + (y + 0.5) * res
            if any(math.hypot(gx - bx, gy - by) < BLACKLIST_RADIUS for bx, by in self.seen_spots):
                continue
            if any(math.hypot(gx - bx, gy - by) < BLACKLIST_RADIUS for bx, by in self.blacklist):
                self.skipped_blacklisted += 1
                continue
            fy_, fx_ = min(group, key=lambda c: (c[0] - cy) ** 2 + (c[1] - cx) ** 2)  # frontier cell itself
            wfx, wfy = ox + (fx_ + 0.5) * res, oy + (fy_ + 0.5) * res
            if any(math.hypot(wfx - ax, wfy - ay) < BLACKLIST_RADIUS for ax, ay in self.alley_spots):
                self.skipped_alley += 1   # deeper in a dead-end alley than the cart can turn: not entered
                continue
            out.append((gx, gy, len(group) * res, wfx, wfy))
        return out

    def reachable(self, free, occupied, res, ox, oy):
        """Cells connected to the cart through free cells at least PASS_HALF from any wall."""
        r = int(math.ceil(PASS_HALF / res))
        tight = np.zeros_like(occupied)
        ys, xs = np.nonzero(occupied)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    yy, xx = ys + dy, xs + dx
                    ok = (yy >= 0) & (yy < free.shape[0]) & (xx >= 0) & (xx < free.shape[1])
                    tight[yy[ok], xx[ok]] = True
        passable = free & ~tight
        reach = np.zeros_like(free)
        rx, ry = self.robot_xy()
        cx, cy = int((rx - ox) / res), int((ry - oy) / res)
        # start from the passable cell nearest the cart (the cart's own cell can be near a wall or unknown)
        ys, xs = np.nonzero(passable)
        if not len(ys):
            return reach
        i = int(np.argmin((ys - cy) ** 2 + (xs - cx) ** 2))
        if (ys[i] - cy) ** 2 + (xs[i] - cx) ** 2 > (1.0 / res) ** 2:
            return reach  # no passable floor within 1 m of the cart: nothing is reachable yet
        queue = deque([(ys[i], xs[i])])
        reach[ys[i], xs[i]] = True
        h, w = free.shape
        while queue:
            y, x = queue.popleft()
            for yy, xx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                if 0 <= yy < h and 0 <= xx < w and passable[yy, xx] and not reach[yy, xx]:
                    reach[yy, xx] = True
                    queue.append((yy, xx))
        return reach

    def on_hold(self, msg):
        if msg.data or self.hold:
            self.hold_seen = time.monotonic()
        if msg.data != self.hold:
            self.info("paused by the watchdog (someone close)" if msg.data else "watchdog pause over")
        self.hold = msg.data

    def on_stop_reason(self, text):
        was = self.sight.held
        self.sight.stop_reason(text)
        if self.sight.held or was:
            self.cam_hold_seen = time.monotonic()
        if self.sight.held and not was:
            self.info("paused: speed_zones holds the cart for the camera (" + text + "); waiting")
        elif was and not self.sight.held:
            self.info("camera hold over")

    def paused(self):
        """Held by the watchdog (someone close) or by speed_zones for the camera (lens covered, someone at it):
        the cart cannot move, but nothing is wrong with the goal or the spot: wait, never count it as stuck."""
        return self.hold or self.sight.held

    def held_since(self, t0):
        return self.paused() or self.hold_seen >= t0 or self.cam_hold_seen >= t0

    def wait_unheld(self):
        while self.paused() and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)

    def has_path(self, goal):
        """Ask Nav2's planner for a path first: a goal with no path is skipped in ~1 s instead of
        triggering Nav2's spin / back-up recoveries for ~40 s."""
        self.path_xy = None
        try:
            path = self.getPath(PoseStamped(), goal, use_start=False)
        except Exception as e:  # planner hiccup: let Nav2 try the goal as before
            self.warn(f"path check failed ({e}); trying the goal anyway")
            return True
        if path is not None and len(path.poses):
            self.path_xy = np.array([(p.pose.position.x, p.pose.position.y) for p in path.poses])
        return path is not None and len(path.poses) > 0

    def still_unknown_near(self, x, y):
        m = self.grid
        res = m.info.resolution
        cx = int((x - m.info.origin.position.x) / res)
        cy = int((y - m.info.origin.position.y) / res)
        r = int(math.ceil(SEEN_RADIUS / res))
        g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        patch = g[max(cy - r, 0):cy + r + 1, max(cx - r, 0):cx + r + 1]
        return bool((patch < 0).any())

    def go(self, x, y, fx, fy, rx, ry, turned=False, backed=False):
        self.no_turn = self.cut = False
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = x, y
        yaw = math.atan2(fy - y, fx - x) if (fx, fy) != (x, y) else math.atan2(y - ry, x - rx)  # face the unknown
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.no_path = not self.has_path(goal)
        if self.no_path:
            self.info("no path there, skipping it")
            return False
        plan = self.turn_plan(x, y, turned)
        if plan[0] == "turn spot":
            sx, sy, syaw = plan[1]
            self.info(f"the path starts behind the cart and there is no room to turn here: driving ahead to "
                      f"({sx:.1f}, {sy:.1f}) where there is, to turn there")
            if not self.drive_to(sx, sy, syaw):
                return False
            rx, ry = self.robot_xy()
            return self.go(x, y, fx, fy, rx, ry, turned=True)
        if plan[0] == "no turn":
            # back out only from a dead end (Levon, 2026-12-07): if the way ahead runs on into unmapped space, the
            # frontiers ahead come first (run() skips this goal); backing out is the last resort there (run())
            if REVERSE_OUT and not backed and plan[1] == "blocked" and self.back_out():
                rx, ry = self.robot_xy()
                return self.go(x, y, fx, fy, rx, ry, backed=True)
            self.no_turn = True
            return False
        if plan[0] == "alley":
            self.cut = True
            self.info("the goal is in an alley too narrow to turn in, with no room to turn beyond it, and the cart is "
                      "at its mouth already: not entering it")
            return True
        if plan[0] == "cut":
            x, y, yaw = plan[1]
            self.cut = True
            self.info(f"the goal is in an alley too narrow to turn in, with no room to turn beyond it: going only to "
                      f"({x:.1f}, {y:.1f}), the last spot on the way with room to turn")
            goal.pose.position.x, goal.pose.position.y = x, y
        elif plan[0] == "travel heading":
            yaw = plan[1]   # no room to turn at the goal: arrive facing the way the cart drives (no turn there)
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goToPose(goal, behavior_tree=BT_XML)
        end = time.monotonic() + GOAL_TIMEOUT
        next_check = time.monotonic() + 2.0
        last = time.monotonic()
        self.stalled = False
        stall_pose, stall_t = self.robot_pose(), time.monotonic()
        while not self.isTaskComplete():
            self.note_trail()
            now = time.monotonic()
            if self.paused():
                end += now - last   # time held by the watchdog does not count against GOAL_TIMEOUT
            last = now
            if now > end:
                self.cancelTask()
                return False
            # stuck in place (e.g. something right at a front corner: forward and the turn are blocked, and Nav2's
            # controller never reverses): give up now instead of after Nav2's recoveries, so the escape move runs
            p = self.robot_pose()
            turned = abs(math.atan2(math.sin(p[2] - stall_pose[2]), math.cos(p[2] - stall_pose[2])))
            if self.paused() or math.hypot(p[0] - stall_pose[0], p[1] - stall_pose[1]) > STALL_DIST or turned > 0.1:
                stall_pose, stall_t = p, now
            elif now - stall_t > STALL_TIME:
                self.info(f"no progress for {STALL_TIME:.0f} s: giving up on this goal for now")
                self.cancelTask()
                self.stalled = True
                return False
            if now > next_check:  # stop early once the point of going there is achieved
                next_check = now + 2.0
                px, py = self.robot_xy()
                if math.hypot(x - px, y - py) < CLOSE_ENOUGH:
                    self.info("close enough, picking the next frontier")
                    self.cancelTask()
                    return True
                if not self.still_unknown_near(fx, fy):
                    self.info("that area is mapped now, picking the next frontier")
                    self.cancelTask()
                    return True
        return self.getResult() == TaskResult.SUCCEEDED

    def clearance(self):
        """Wall-distance map of the current SLAM map (cached per map message)."""
        if self._clear[0] is not self.grid:
            self._clear = (self.grid, clearance_map(self.grid))
        return self._clear[1]

    def room_here(self):
        """Clearance (m) all round the cart: SLAM map walls and the local costmap's lethal cells (lidar + camera)."""
        mx, my, _ = self.robot_pose()
        c = clear_at(self.clearance(), mx, my)
        try:
            t = self.tf.lookup_transform("odom", "base_link", rclpy.time.Time()).transform.translation
            c = min(c, layer_clearance(self.layers, t.x, t.y))
        except Exception:  # tf2 exceptions: the map alone
            pass
        return c

    def turn_plan(self, x, y, turned=False):
        """What the path in self.path_xy asks of the cart's turning (see the module-level turn_decision())."""
        if self.path_xy is None or len(self.path_xy) < 2:
            return ("ok", None)
        rx, ry, ryaw = self.robot_pose()
        return turn_decision(self.clearance(), self.path_xy, rx, ry, ryaw, self.room_here(), turned)

    def drive_to(self, x, y, yaw, timeout=90.0):
        """Plain Nav2 goal (no frontier logic): True once within 0.3 m. Straight ahead, so no turn on the way."""
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goToPose(goal, behavior_tree=BT_XML)
        end = time.monotonic() + timeout
        stall_pose, stall_t = self.robot_xy(), time.monotonic()
        while not self.isTaskComplete():
            rclpy.spin_once(self, timeout_sec=0.2)
            self.note_trail()
            now, p = time.monotonic(), self.robot_xy()
            if math.hypot(x - p[0], y - p[1]) < 0.3:
                self.cancelTask()
                return True
            if self.paused() or math.hypot(p[0] - stall_pose[0], p[1] - stall_pose[1]) > STALL_DIST:
                stall_pose, stall_t = p, now
            if now > end or now - stall_t > STALL_TIME:
                self.info("could not get to the spot with room to turn")
                self.cancelTask()
                self.stalled = True
                return False
        p = self.robot_xy()
        return math.hypot(x - p[0], y - p[1]) < 0.5

    def note_trail(self):
        """Add the cart's map position to the trail every TRAIL_STEP m (and keep the file up to date)."""
        try:
            x, y, yaw = self.robot_pose()
        except Exception:  # tf2: no pose right now
            return
        if self.trail and math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.5:
            self.trail = []   # moved while not watched (pushed by hand between runs): that is not a way it drove
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= TRAIL_STEP:
            self.trail.append((x, y))
            del self.trail[:-400]   # the last ~40 m
            save_trail(TRAIL_FILE, self.trail)
        # The floor the cart's own body has covered is free up to the cart's top: count it as seen, so a back-up
        # retracing the way it came is allowed (2026-12-07, run 2228: stuck 0.45 m from a wall, "40 cells behind
        # never seen by the camera": the strip beside the rear it had just driven through, outside the camera's view).
        b = getattr(self, "body_pose", None)
        if b is None or math.hypot(x - b[0], y - b[1]) >= 0.05 or angle_off(yaw, b[2]) >= 0.1:
            self.body_pose = (x, y, yaw)
            self.seen.update(outline_cells(x, y, yaw))
        cell = (int(round(x / VISIT_CELL)), int(round(y / VISIT_CELL)))
        if cell not in self.visited:
            self.visited.add(cell)
            if time.monotonic() - self.memory_saved > 5.0:
                self.save_memory()
        v = self.view_pose
        if CAM_GATE and not self.sight.looking(time.monotonic()):
            self.view_pose = None   # the camera does not see right now: what lies ahead is not "seen floor"
            # (None: the first moment it sees again adds its view at once)
        elif self.grid is not None and (v is None or math.hypot(x - v[0], y - v[1]) >= TRAIL_STEP
                                      or angle_off(yaw, v[2]) >= 0.2):
            self.view_pose = (x, y, yaw)
            self.seen.update(camera_view(self.clearance(), x, y, yaw))
            if time.monotonic() - self.seen_saved > 5.0:
                self.seen_saved = time.monotonic()
                save_seen(SEEN_FILE, self.seen, (x, y))

    def save_memory(self):
        self.memory_saved = time.monotonic()
        save_memory(MEMORY_FILE, self.visited, self.alley_spots)

    def map_to_odom(self):
        """(dx, dy, dyaw) taking map points to odom points (from the cart's pose in both frames)."""
        mx, my, myaw = self.robot_pose()
        t = self.tf.lookup_transform("odom", "base_link", rclpy.time.Time()).transform
        q = t.rotation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        a = oyaw - myaw
        c, s = math.cos(a), math.sin(a)
        return t.translation.x - (c * mx - s * my), t.translation.y - (s * mx + c * my), a

    def lethal_on(self, route):
        """(layer names, x, y) of the first route pose (after the first: the cart stands there) whose outline
        (+5 cm) holds a lethal local-costmap cell, or None. Headings: along the route, as driven forward."""
        dx, dy, a = self.map_to_odom()
        c, s = math.cos(a), math.sin(a)
        for k in range(1, len(route)):
            hyaw = math.atan2(route[k - 1][1] - route[k][1], route[k - 1][0] - route[k][0])
            px, py = route[k]
            hit = nearest_lethal(self.layers, dx + c * px - s * py, dy + s * px + c * py, hyaw + a, search=0.05)
            if hit is not None and hit[2] <= 0.05:
                return " + ".join(hit[3]), px, py
        return None

    def back_out(self):
        """No room to turn, nothing ahead: reverse along the trail to the nearest point with room to turn (see
        REVERSE_OUT). True if it got there."""
        try:
            mx, my, myaw = self.robot_pose()
        except Exception:
            return False
        cm = self.clearance()
        plan = back_out_plan(cm, self.trail, mx, my) or straight_back_plan(cm, mx, my, myaw)
        if plan is None:
            self.info(f"no room to turn, and no spot with room within {REVERSE_MAX:.0f} m behind (along its trail "
                      "or straight back)")
            return False
        route, length = plan
        unseen = unseen_cells(self.seen, route, myaw)
        if unseen > UNSEEN_OK:
            self.warn(f"not backing out: {unseen} cells of the way back were never seen by the camera this run "
                      "(something above the lidars could be there)")
            return False
        # nothing the costmap knows of (lidar or camera, e.g. a table top seen on the way in) may sit in the cart's
        # outline anywhere on the way back
        try:
            hit = self.lethal_on(route)
        except Exception as e:  # tf2 / no layers yet
            self.warn(f"not backing out: cannot check the way back ({e})")
            return False
        if hit:
            self.warn(f"not backing out: the costmap has an obstacle ({hit[0]}) on the way back near "
                      f"({hit[1]:.1f}, {hit[2]:.1f})")
            return False
        tx, ty = route[-1]
        self.info(f"no room to turn here and none ahead: backing out slowly along the way it came, "
                  f"{length:.1f} m to ({tx:.1f}, {ty:.1f}) where it can turn")
        cmd = Twist()
        end = time.monotonic() + length / REVERSE_SPEED * 3 + 10
        last_p, last_t = (mx, my), time.monotonic()
        reached = False
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            x, y, yaw = self.robot_pose()
            if math.hypot(tx - x, ty - y) < 0.05 or clear_at(cm, x, y) >= TURN_RADIUS:
                reached = True   # at the spot, or room to turn already
                break
            v, w, off = reverse_cmd(route, x, y, yaw)
            if off > REVERSE_OFF:
                self.warn(f"backing out: {off:.2f} m off the trail, stopping")
                break
            if self.hold or math.hypot(x - last_p[0], y - last_p[1]) > 0.03:
                last_p, last_t = (x, y), time.monotonic()
            elif time.monotonic() - last_t > 10.0:
                self.warn("backing out: no progress for 10 s (something behind?), stopping")
                break
            cmd.linear.x, cmd.angular.z = v, w
            self.cmd_pub.publish(cmd)
        cmd.linear.x = cmd.angular.z = 0.0
        for _ in range(3):
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)
        if reached:
            # the reversed part is no longer "the way in"
            k = int(np.argmin([math.hypot(px - tx, py - ty) for px, py in self.trail]))
            del self.trail[k + 1:]
            save_trail(TRAIL_FILE, self.trail)
            self.info("backed out to a spot with room to turn")
        return reached

    def stuck_reason(self):
        """(text, distance) naming the lethal local-costmap cell nearest the cart outline, e.g.
        ("stuck: obstacle at (3.42, -1.10), 0.04 m from the front-left corner (camera)", 0.04). The distance is
        from the cell to the outline (0 = inside it). None if the costmap or the cart's pose is not known."""
        try:
            mx, my, myaw = self.robot_pose()
            t = self.tf.lookup_transform("odom", "base_link", rclpy.time.Time()).transform
        except Exception as e:  # tf2 exceptions
            self.warn(f"stuck check: no pose ({e})")
            return None
        q = t.rotation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        found = nearest_lethal(self.layers, t.translation.x, t.translation.y, oyaw)
        if found is None:
            if not self.layers:
                return "stuck: the cart did not move (no costmap layers received to say why)", 9.0
            return (f"stuck: the cart did not move, and the local costmap has no obstacle within "
                    f"{STUCK_SEARCH:.1f} m of it"), 9.0
        bx, by, dist, names = found
        c, s = math.cos(myaw), math.sin(myaw)
        px, py = mx + c * bx - s * by, my + s * bx + c * by
        return (f"stuck: obstacle at ({px:.2f}, {py:.2f}), "
                + ("inside the cart outline" if dist <= 0 else f"{dist:.2f} m from the {side_name(bx, by)}")
                + f" ({' + '.join(names)})"), dist

    def room(self):
        """Free distance (m) straight ahead of the cart's front and behind its back, within its width (+5 cm),
        from the latest /scan (in base_link). 9 when nothing is seen."""
        m = self.scan
        if m is None:
            return 9.0, 9.0
        r = np.asarray(m.ranges)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        f = np.isfinite(r)
        x, y = r[f] * np.cos(a[f]), r[f] * np.sin(a[f])
        lane = np.abs(y) < 0.47
        ahead, behind = x[lane & (x > 0.8)] - 0.8, -0.8 - x[lane & (x < -0.8)]
        return (float(ahead.min()) if len(ahead) else 9.0), (float(behind.min()) if len(behind) else 9.0)

    def escape(self):
        """Stuck: drive ESCAPE_DIST straight forward, or if that is not possible straight back (real cart: only over
        floor the camera has seen this run), with our own slow /cmd_vel commands (they still pass speed_zones and the
        collision monitor, which block only motion TOWARD something). True if the cart moved.
        Not Nav2's DriveOnHeading/BackUp: they check the padded costmap footprint at the cart's CURRENT pose first,
        so with anything within ~10 cm of the outline (e.g. a wall right behind) they refused at once ("Collision
        Ahead"), even to drive away from it (run explore_20261206_2335: room ahead 2.87 m, it never moved)."""
        self.wait_unheld()   # a camera / watchdog hold zeroes every move: wait for it, do not try into it
        front, back = self.room()
        try:
            x, y, yaw = self.robot_pose()
            ox, oy, oyaw = self.odom_pose()
        except Exception as e:  # tf2: no pose
            self.warn(f"stuck: cannot escape, no pose ({e})")
            return False
        moves = []
        ahead = lane_lethal(self.layers, ox, oy, oyaw, +1, ESCAPE_DIST)
        if front < ESCAPE_DIST + ESCAPE_GAP or ahead is not None:
            self.info("stuck: no short move forward: " + (f"the lidars see something {front:.2f} m ahead"
                      if front < ESCAPE_DIST + ESCAPE_GAP else f"the costmap has an obstacle ({ahead[0]}) "
                      f"{ahead[1]:.2f} m ahead"))
        else:
            moves.append(("forward", +1))
        back_why = None
        if back < ESCAPE_DIST + ESCAPE_GAP:
            back_why = f"the lidars see something {back:.2f} m behind"
        elif not ESCAPE_REVERSE:
            if not REVERSE_OUT:
                back_why = "reversing is off"
            else:   # real cart: only over floor the camera has seen, nothing remembered there
                route = [(x - d * math.cos(yaw), y - d * math.sin(yaw))
                         for d in np.arange(0.0, ESCAPE_DIST + 0.01, 0.05)]
                unseen = unseen_cells(self.seen, route, yaw)
                if unseen > UNSEEN_OK:
                    back_why = f"{unseen} cells behind were never seen by the camera this run"
        if back_why is None:
            behind = lane_lethal(self.layers, ox, oy, oyaw, -1, ESCAPE_DIST)
            if behind is not None:
                back_why = f"the costmap has an obstacle ({behind[0]}) {behind[1]:.2f} m behind"
        if back_why is None:
            moves.append(("back", -1))
            if back > front:
                moves.reverse()   # more room behind: back up first
        else:
            self.info("stuck: no short move back: " + back_why)
        self.info(f"room ahead {front:.2f} m, behind {back:.2f} m")
        for name, sign in moves:
            self.info(f"stuck: trying a short move {name} ({ESCAPE_DIST} m) to get room to turn")
            moved = self.straight_move(sign, ESCAPE_DIST)
            self.info(f"moved {moved:.2f} m {name}")
            if moved > 0.1:
                return True
        return False

    def odom_pose(self):
        """(x, y, yaw) of the cart in the odom frame (the costmap layers' frame)."""
        t = self.tf.lookup_transform("odom", "base_link", rclpy.time.Time()).transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                                                            1 - 2 * (q.y * q.y + q.z * q.z))

    def straight_move(self, sign, dist, speed=ESCAPE_SPEED):
        """Drive straight forward (sign +1) or back (-1) up to dist m at speed on /cmd_vel. Stops early when the
        lidars or the costmap show something in the lane ahead (in the direction of travel), or with no progress
        for 5 s (speed_zones / the collision monitor / the watchdog holding it). Returns the distance moved."""
        cmd = Twist()
        x0, y0 = self.robot_xy()
        end = time.monotonic() + dist / speed * 3 + 5
        last_p, last_t = (x0, y0), time.monotonic()
        moved = 0.0
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            self.note_trail()
            x, y = self.robot_xy()
            moved = math.hypot(x - x0, y - y0)
            if moved >= dist:
                break
            front, back = self.room()
            if (front if sign > 0 else back) < ESCAPE_GAP:
                self.info(f"short move: something {ESCAPE_GAP:.2f} m {'ahead' if sign > 0 else 'behind'}, stopping")
                break
            try:
                ox, oy, oyaw = self.odom_pose()
                if lane_lethal(self.layers, ox, oy, oyaw, sign, ESCAPE_GAP) is not None:
                    self.info("short move: the costmap has an obstacle right in the way, stopping")
                    break
            except Exception:  # tf2
                break
            if self.hold or math.hypot(x - last_p[0], y - last_p[1]) > 0.02:
                last_p, last_t = (x, y), time.monotonic()
            elif time.monotonic() - last_t > 5.0:
                self.warn("short move: no progress for 5 s (blocked by the safety checks?), stopping")
                break
            cmd.linear.x, cmd.angular.z = sign * speed, 0.0
            self.cmd_pub.publish(cmd)
        cmd.linear.x = cmd.angular.z = 0.0
        for _ in range(3):
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)
        x, y = self.robot_xy()
        return math.hypot(x - x0, y - y0)

    def _waitForNodeToActivate(self, node_name):
        """Like BasicNavigator's, but each get_state call times out and is retried. Under load an answer can get
        lost, and the stock version then waits forever (2026-12-07: Start, Nav2 active, the cart never moved and
        the log stayed empty). After 6 lost answers in a row, the navigate_to_pose action server being there is
        taken as Nav2 up (the same check explore_ctl uses)."""
        from lifecycle_msgs.srv import GetState
        client = self.create_client(GetState, f"{node_name}/get_state")
        while not client.wait_for_service(timeout_sec=1.0):
            self.info(f"{node_name}/get_state service not available, waiting...")
        lost = 0
        while rclpy.ok():
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
            if future.done() and future.result() is not None:
                lost = 0
                if future.result().current_state.label == "active":
                    return
                self.info(f"{node_name} is {future.result().current_state.label}, waiting for active...")
            else:
                future.cancel()
                lost += 1
                if lost >= 6 and self.nav_to_pose_client.server_is_ready():
                    self.info(f"{node_name}/get_state did not answer {lost} times, but navigate_to_pose is up: going on")
                    return
                self.info(f"{node_name}/get_state did not answer (try {lost}), asking again")
            time.sleep(1.0)

    def run(self, max_hours):
        self._waitForNodeToActivate("bt_navigator")  # Nav2 is up (no AMCL here: SLAM localizes)
        end = time.monotonic() + max_hours * 3600
        while rclpy.ok():
            if time.monotonic() > end:
                self.warn(f"still exploring after {max_hours} h: stopping and saving what is mapped so far")
                return "time limit"
            rclpy.spin_once(self, timeout_sec=1.0)
            if self.grid is None or not self.tf.can_transform("map", "base_link", rclpy.time.Time()):
                self.info("waiting for the map and the cart's position...")
                continue
            self.note_trail()
            rx, ry = self.robot_xy()
            # a frontier right under the cart cannot be explored by driving to it: the sensors already see
            # everything they can from here, so skip it for good
            options = []
            # ... and so is one at a spot the cart has stood on before (see MEMORY_FILE)
            for f in self.frontiers():
                if math.hypot(f[0] - rx, f[1] - ry) < CLOSE_ENOUGH or visited_near(self.visited, f[0], f[1]):
                    self.seen_spots.append(f[:2])
                else:
                    options.append(f)
            # goals that need a turn the cart had no room for: skipped until it has moved (run 0007, 2026-12-07:
            # it stopped at the first such goal behind it, with frontiers straight ahead down the corridor)
            if self.turn_skip and math.hypot(rx - self.turn_skip_at[0], ry - self.turn_skip_at[1]) > TURN_SKIP_MOVE:
                self.turn_skip = []
                self.turn_backed = False
            skipped_turn = [f for f in options
                            if any(math.hypot(f[0] - sx, f[1] - sy) < BLACKLIST_RADIUS for sx, sy in self.turn_skip)]
            options = [f for f in options if f not in skipped_turn]
            if not options and skipped_turn and REVERSE_OUT and not self.turn_backed and self.back_out():
                # every goal left needs a turn the cart has no room for here, and nothing ahead helped: back out
                # (slowly, over camera-seen floor, only to the nearest spot with room) and try them again
                self.turn_backed = True
                self.turn_skip = []
                continue
            if not options and skipped_turn:
                why = self.turn_skip_why + (f" (and the other {len(skipped_turn) - 1} frontiers also need a turn "
                                            "it has no room for)" if len(skipped_turn) > 1 else "")
                self.warn("STOPPED: " + why)
                return why
            if not options:
                if self.skipped_blacklisted and self.nopath_goals and self.nopath_at is not None and math.hypot(
                        rx - self.nopath_at[0], ry - self.nopath_at[1]) <= STUCK_MOVE and not any(
                        b not in self.nopath_goals for b in self.blacklist):
                    why = (f"Nav2's planner found no path from where the cart stands to any of the "
                           f"{len({(round(a, 1), round(b, 1)) for a, b in self.nopath_goals})} frontiers it tried, "
                           f"and the cart did not move (planner_server says why in the stack log: "
                           f"'Failed to create plan'); the area is not fully mapped")
                    self.warn("STOPPED: " + why)
                    return why
                if self.skipped_blacklisted:
                    why = (f"all frontiers blacklisted ({self.skipped_blacklisted} left, each near a goal that "
                           f"failed); the area is not fully mapped")
                    self.warn("STOPPED: " + why)
                    return why
                alley = (f" ({self.skipped_alley} not entered: inside alleys too narrow to turn in, they would need "
                         f"reversing)") if self.skipped_alley else ""
                self.info("No frontiers left: exploration done." + alley)
                return "done" + alley
            # near and long is best; with no room to turn here, frontiers ahead come first (behind ones stay allowed:
            # the cart drives ahead to a spot where it can turn)
            ryaw = self.robot_pose()[2]
            behind_cost = BEHIND_PENALTY if self.room_here() < TURN_RADIUS else 0.0
            if self.turn_skip:
                behind_cost = 1000.0   # a goal behind just proved unreachable without a turn: those ahead first

            def cost(f):
                off = abs(math.atan2(math.sin(math.atan2(f[1] - ry, f[0] - rx) - ryaw),
                                     math.cos(math.atan2(f[1] - ry, f[0] - rx) - ryaw)))
                failed = any(math.hypot(f[0] - bx, f[1] - by) < BLACKLIST_RADIUS for bx, by in self.failed)
                return (math.hypot(f[0] - rx, f[1] - ry) - SIZE_WEIGHT * f[2] + (behind_cost if off > ALIGN_LIMIT else 0)
                        + (FAIL_PENALTY if failed else 0))
            x, y, length, fx, fy = min(options, key=cost)
            self.info(f"{len(options)} frontiers; going to ({x:.1f}, {y:.1f}), {length:.1f} m long, "
                      f"{math.hypot(x - rx, y - ry):.1f} m away")
            quick = held = 0
            start_xy = self.robot_xy()   # to tell a stuck cart from an unreachable goal
            ever_held = False
            while True:
                self.wait_unheld()
                t0 = time.monotonic()
                ok = self.go(x, y, fx, fy, rx, ry)
                if ok or self.no_path or self.no_turn:
                    break
                ever_held = ever_held or self.held_since(t0)
                if self.held_since(t0) and held < PAUSE_RETRIES:
                    held += 1
                    self.warn("the goal failed while the cart was held (watchdog or camera); trying it again")
                    rx, ry = self.robot_xy()
                    continue
                if time.monotonic() - t0 <= QUICK_FAIL and quick < QUICK_RETRIES:
                    quick += 1
                    self.warn("Nav2 dropped the goal at once (busy?); trying it again")
                    time.sleep(2.0)
                    continue
                break
            if self.no_turn:
                # the way to that goal starts with a turn the cart has no room for, there is no wider spot ahead to
                # turn in and no way to back out: try the other frontiers first (those ahead need no turn); stop
                # only when every one left needs such a turn (above)
                self.turn_skip_why = (
                    f"stuck: no room to turn toward the next goal ({x:.1f}, {y:.1f}) here (turning needs "
                    f"{2 * TURN_RADIUS:.1f} m all round, it has {2 * self.room_here():.1f} m) and no wider spot "
                    "ahead, and " + ("no way to back out over floor the camera has seen" if REVERSE_OUT
                                     else "reversing is off"))
                self.info(f"no room to turn toward ({x:.1f}, {y:.1f}) here: trying the other frontiers first")
                self.turn_skip.append((x, y))
                self.turn_skip_at = self.robot_xy()
                continue
            if self.no_path:
                blocked = start_blocked(self.gcost, self.grid, *self.robot_xy())
                if blocked:
                    # not the goal's fault: no path leaves the cart's own spot. Never blacklist for it.
                    self.warn("no path from where the cart stands: " + blocked)
                    if self.start_escapes < START_ESCAPES:
                        self.start_escapes += 1
                        if self.escape():
                            self.info("moved off it; trying the frontiers again")
                            continue
                    why = ("stuck: Nav2's planner cannot start from where the cart stands: " + blocked
                           + ". No short move forward or back was possible (see the lines above). Push the cart "
                           "1 m into open space and press Start again (no Reset needed)")
                    self.warn("STOPPED: " + why)
                    return why
                here = self.robot_xy()
                if self.nopath_at is None or math.hypot(here[0] - self.nopath_at[0],
                                                        here[1] - self.nopath_at[1]) > STUCK_MOVE:
                    self.nopath_goals, self.nopath_at = [], here
                self.nopath_goals.append((x, y))
            elif ok:
                self.nopath_goals, self.nopath_at = [], None
                self.turn_backed = False
            if ok and self.cut and self.still_unknown_near(fx, fy):
                self.alley_spots.append((fx, fy))
                self.info(f"frontier at ({fx:.1f}, {fy:.1f}) is deeper in a dead-end alley than the cart can turn: "
                          "not entering it")
            escape_tried = not ok and not self.no_path and (self.stalled or time.monotonic() - t0 > QUICK_FAIL) \
                and not self.held_since(t0)
            if escape_tried and self.escape():
                # Nav2 really tried and got stuck (a 1.6 m cart in a dead end often cannot turn on the spot):
                # after a short straight move the turn may fit, so try the goal once more
                rx, ry = self.robot_xy()
                ok = self.go(x, y, fx, fy, rx, ry)
            if not ok:
                ever_held = ever_held or self.held_since(t0)
                moved = math.hypot(self.robot_xy()[0] - start_xy[0], self.robot_xy()[1] - start_xy[1])
                stuck = self.stuck_reason() if moved < STUCK_MOVE and not ever_held else None
                # Nav2 tried and the cart did not move at all: the cart is stuck, the goal is not to blame (a
                # blacklist here would throw away every frontier one by one). Stop and say what holds it.
                # A goal with no path is still skipped, unless the cart itself sits on an obstacle.
                if stuck and (not self.no_path or stuck[1] <= 0.0):
                    why = stuck[0] + ("; no short move forward or back was possible (see the lines above)"
                                      if escape_tried else "")
                    self.warn("STOPPED: " + why)
                    return why
                n = 1 + sum(math.hypot(x - bx, y - by) < BLACKLIST_RADIUS for bx, by in self.failed)
                self.failed.append((x, y))
                if n < FAIL_LIMIT:
                    self.warn(f"could not reach ({x:.1f}, {y:.1f}); trying other frontiers first, this one again later")
                    continue
                self.warn(f"could not reach ({x:.1f}, {y:.1f}) ({n} tries); skipping that area")
                self.blacklist.append((x, y))


def corridor_centre(free, occupied, res, half=CORRIDOR_HALF):
    """Free cells on a corridor's centre line: their distance to the nearest occupied cell is >= half and no smaller
    than any of their 8 neighbours' (a ridge of the distance map; a plateau 2 cells wide in an even-width corridor
    counts too). Cells closer than half to the map edge are left out (Nav2's costmap can lag the growing map)."""
    from scipy.ndimage import distance_transform_edt, maximum_filter
    dist = distance_transform_edt(~occupied) * res
    ridge = free & (dist >= half) & (dist >= maximum_filter(dist, size=3, mode="nearest") - 1e-6)
    r = int(math.ceil(half / res))
    ridge[:r, :] = ridge[-r:, :] = False
    ridge[:, :r] = ridge[:, -r:] = False
    return ridge


def clearance_map(m):
    """(distance to the nearest occupied cell in m per cell, free mask, res, ox, oy) of an OccupancyGrid."""
    from scipy.ndimage import distance_transform_edt
    g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
    occupied = g >= 50
    res = m.info.resolution
    return (distance_transform_edt(~occupied) * res, (g >= 0) & (g < 50), res,
            m.info.origin.position.x, m.info.origin.position.y)


def clear_at(cm, x, y):
    """Wall clearance (m) at map point x, y: 0 off the map, on unknown or occupied cells."""
    dist, free, res, ox, oy = cm
    i, j = int((y - oy) / res), int((x - ox) / res)
    if not (0 <= i < dist.shape[0] and 0 <= j < dist.shape[1]) or not free[i, j]:
        return 0.0
    return float(dist[i, j])


def layer_clearance(layers, x, y):
    """Distance (m) from x, y (odom) to the nearest lethal cell of the given costmap layers (9 if none)."""
    best = 9.0
    for m in layers.values():
        g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        ys, xs = np.nonzero(g >= 100)
        if len(xs):
            res, o = m.info.resolution, m.info.origin.position
            best = min(best, float(np.hypot(o.x + (xs + 0.5) * res - x, o.y + (ys + 0.5) * res - y).min()))
    return best


def angle_off(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def turn_spot_ahead(cm, x, y, yaw, search=TURN_SEARCH, why=False):
    """Nearest spot ahead of (x, y, yaw) with TURN_RADIUS (+5 cm) of room, reached over known free floor at least
    PASS_HALF from walls without going backwards: only cells in front of (x, y) are searched (the half-plane ahead,
    so a slanted or gently bending corridor is followed), and the spot must lie within ALIGN_LIMIT of the heading,
    0.3 - search m away (along the floor). (x, y, yaw) of it, or None. With why=True, (spot, reason): reason "room"
    (found), "unknown" (none found, but the floor ahead runs into unmapped space: the way may go on), "blocked"
    (none found and the known floor ahead is closed: a dead end as far as the map knows)."""
    dist, free, res, ox, oy = cm
    h, w = dist.shape
    c, s = math.cos(yaw), math.sin(yaw)
    i0, j0 = int((y - oy) / res), int((x - ox) / res)
    if not (0 <= i0 < h and 0 <= j0 < w):
        return (None, "unknown") if why else None
    seen = {(i0, j0): 0.0}
    queue = deque([(i0, j0)])
    best, reached_unknown = None, False
    while queue:
        i, j = queue.popleft()
        d = seen[(i, j)]
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ni, nj = i + di, j + dj
            if (ni, nj) in seen:
                continue
            px, py = ox + (nj + 0.5) * res - x, oy + (ni + 0.5) * res - y
            if px * c + py * s < -0.1:
                continue   # behind the cart
            if not (0 <= ni < h and 0 <= nj < w) or (not free[ni, nj] and dist[ni, nj] > 0):
                reached_unknown = True
                continue
            if not free[ni, nj] or dist[ni, nj] < PASS_HALF or d + res > search:
                continue
            seen[(ni, nj)] = d + res
            r = math.hypot(px, py)
            if r >= 0.3 and dist[ni, nj] >= TURN_RADIUS + 0.05 and \
                    angle_off(math.atan2(py, px), yaw) <= ALIGN_LIMIT and (best is None or d + res < best[0]):
                best = (d + res, ox + (nj + 0.5) * res, oy + (ni + 0.5) * res)
            queue.append((ni, nj))
        if best is not None and queue and seen[queue[0]] > best[0]:
            break   # breadth-first: nothing nearer is left
    if best is not None:
        spot = (best[1], best[2], math.atan2(best[2] - y, best[1] - x))
        return (spot, "room") if why else spot
    return (None, "unknown" if reached_unknown else "blocked") if why else None


def point_along(path, dist):
    """Index of the first path point at least dist along the path from its start (last index if shorter)."""
    seg = np.hypot(*np.diff(path, axis=0).T)
    along = np.concatenate([[0.0], np.cumsum(seg)])
    return int(min(np.searchsorted(along, dist), len(path) - 1))


def turn_decision(cm, path, rx, ry, ryaw, room_here, turned=False, look=1.2):
    """How the cart should take a planned path, given that it must never turn on the spot without room to and
    never reverses:
      ("turn spot", (x, y, yaw))  the path starts more than ALIGN_LIMIT off the heading, the cart has no room to
                                  turn here, but straight ahead there is a spot with room: drive there first
      ("no turn", why)            ... and there is no such spot ahead; why: "blocked" (a dead end as far as the map
                                  knows) or "unknown" (the floor ahead runs into unmapped space: it may open up)
      ("cut", (x, y, yaw))        the goal lies in an alley too narrow to turn in, with no room to turn beyond it
                                  in the known map: stop at the last path point with room to turn instead
      ("alley", None)             ... and that last point is where the cart already is: do not enter
      ("travel heading", yaw)     no room to turn at the goal: arrive facing the direction of travel
      ("ok", None)                nothing to change"""
    path = np.asarray(path, float)
    k = point_along(path, look)
    need = math.atan2(path[k, 1] - ry, path[k, 0] - rx)
    if angle_off(need, ryaw) > ALIGN_LIMIT and room_here < TURN_RADIUS and not turned:
        spot, why = turn_spot_ahead(cm, rx, ry, ryaw, why=True)
        return ("turn spot", spot) if spot else ("no turn", why)
    gx, gy = path[-1]
    if clear_at(cm, gx, gy) >= TURN_RADIUS:
        return ("ok", None)
    j = max(0, len(path) - 1 - point_along(path[::-1], 1.0))
    travel = math.atan2(gy - path[j, 1], gx - path[j, 0])
    if turn_spot_ahead(cm, gx, gy, travel, why=True)[1] != "blocked":
        return ("travel heading", travel)   # room to turn further on, or the alley runs on into unmapped space
    rooms = np.array([clear_at(cm, px, py) for px, py in path])
    ok = np.nonzero(rooms >= TURN_RADIUS)[0]
    if not len(ok):
        return ("travel heading", travel)   # already in the alley, no room anywhere on the way: go on, forward
    i = int(ok[-1])
    seg = np.hypot(*np.diff(path[i:], axis=0).T)
    if seg.sum() <= ALLEY_DEPTH:
        return ("travel heading", travel)   # only a short way past the last room to turn: no real dead end
    if i == 0 or math.hypot(path[i, 0] - rx, path[i, 1] - ry) < CLOSE_ENOUGH:
        return ("alley", None)   # the cart is at the alley's mouth already: the sensors see from here what they can
    back = max(0, i - 5)
    return ("cut", (float(path[i, 0]), float(path[i, 1]),
                    math.atan2(path[i, 1] - path[back, 1], path[i, 0] - path[back, 0])))


def slam_session():
    """Start time of the running slam_toolbox process ("" if none): the trail and the camera-seen cells are in its
    map frame, so they are only reused while the same SLAM process runs (a stack restart or Reset starts over)."""
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            if open(f"/proc/{pid}/comm").read().strip().startswith("async_slam_tool"):
                return open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()[19]   # starttime
        except OSError:
            continue
    return ""


def start_blocked(gcost, grid, x, y):
    """Why Nav2's planner cannot start from map point x, y (the cart's centre), or None if it can (or unknown).
    gcost: the global costmap (OccupancyGrid, map frame); grid: the SLAM map, to say where the obstacle comes from."""
    if gcost is None:
        return None
    i = gcost.info
    res, ox, oy = i.resolution, i.origin.position.x, i.origin.position.y
    c, r = int((x - ox) / res), int((y - oy) / res)
    if not (0 <= r < i.height and 0 <= c < i.width):
        return None
    g = np.asarray(gcost.data, dtype=np.int16).reshape(i.height, i.width)
    if g[r, c] < START_BLOCKED:
        return None
    k = int(math.ceil(1.0 / res))
    r0, c0 = max(r - k, 0), max(c - k, 0)
    ys, xs = np.nonzero(g[r0:r + k + 1, c0:c + k + 1] >= 100)
    if not len(xs):
        return f"the global costmap marks its centre ({x:.2f}, {y:.2f}) as blocked"
    d = np.hypot(xs + c0 - c, ys + r0 - r) * res
    j = int(np.argmin(d))
    px, py = ox + (xs[j] + c0 + 0.5) * res, oy + (ys[j] + r0 + 0.5) * res
    src = ""
    if grid is not None:
        m = grid.info
        mc, mr = int((px - m.origin.position.x) / m.resolution), int((py - m.origin.position.y) / m.resolution)
        if 0 <= mr < m.height and 0 <= mc < m.width and grid.data[mr * m.width + mc] >= 50:
            src = (" in the SLAM map (often a person or a thing that stood there while the map was made; cells under "
                   "the cart cannot be seen again to clear them)")
    return (f"an obstacle at ({px:.2f}, {py:.2f}), {d[j]:.2f} m from the cart's centre{src}; the planner treats "
            f"everything within {FOOT_Y:.2f} m of an obstacle as a wall")


def visited_near(visited, x, y, radius=CLOSE_ENOUGH):
    """True if a visited cell (see VISIT_CELL) lies within radius of (x, y)."""
    r = int(math.ceil(radius / VISIT_CELL))
    cx, cy = int(round(x / VISIT_CELL)), int(round(y / VISIT_CELL))
    for i in range(cx - r, cx + r + 1):
        for j in range(cy - r, cy + r + 1):
            if (i, j) in visited and math.hypot(i * VISIT_CELL - x, j * VISIT_CELL - y) < radius:
                return True
    return False


def load_memory(path, max_age=7200.0):
    """(visited cells, alley spots) saved by an earlier run on this SLAM map, else (set(), [])."""
    import json
    try:
        d = json.loads(open(path).read())
        if time.time() - d["t"] < max_age and d.get("slam") == slam_session():
            return {tuple(c) for c in d["visited"]}, [tuple(a) for a in d["alley"]]
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return set(), []


def save_memory(path, visited, alleys):
    import json
    try:
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"t": time.time(), "slam": SLAM_SESSION, "visited": sorted(visited),
                       "alley": [list(a) for a in alleys]}, f)
        os.replace(tmp, path)
    except OSError:
        pass


def load_trail(path, max_age=7200.0):
    import json
    try:
        d = json.loads(open(path).read())
        ok = time.time() - d["t"] < max_age and d.get("slam") == slam_session()
        return [tuple(p) for p in d["trail"]] if ok else []
    except (OSError, ValueError, KeyError, TypeError):
        return []


def save_trail(path, trail):
    import json
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"t": time.time(), "slam": SLAM_SESSION,
                       "trail": [[round(x, 3), round(y, 3)] for x, y in trail]}, f)
        os.replace(tmp, path)
    except OSError:
        pass


def camera_view(cm, x, y, yaw, step=0.05):
    """Set of SEEN_CELL cells (ix, iy) the front camera of a cart at (x, y, yaw) on the map sees: CAM_FOV each
    side, CAM_NEAR - CAM_RANGE m from the lens, each ray stopped by a wall or unknown space on the SLAM map."""
    dist, free, res, ox, oy = cm
    h, w = dist.shape
    cx, cy = x + CAM_X * math.cos(yaw), y + CAM_X * math.sin(yaw)
    cells = set()
    for a in np.linspace(yaw - CAM_FOV, yaw + CAM_FOV, 121):   # 3.3 cm apart at 3 m: no gaps between rays
        ca, sa = math.cos(a), math.sin(a)
        d = step
        while d <= CAM_RANGE:
            px, py = cx + d * ca, cy + d * sa
            i, j = int((py - oy) / res), int((px - ox) / res)
            if not (0 <= i < h and 0 <= j < w) or not free[i, j]:
                break
            if d >= CAM_NEAR:
                cells.add((int(math.floor(px / SEEN_CELL)), int(math.floor(py / SEEN_CELL))))
            d += step
    return cells


class CameraSight:
    """Is the front camera really looking now? Fed /camera/blocked (one message per camera frame, "" = clear view)
    and /speed_zones/stop_reason. Free of ROS."""

    def __init__(self, stale=None, clear_for=None):
        self.stale = CAM_STALE if stale is None else stale
        self.clear_for = CAM_CLEAR_FOR if clear_for is None else clear_for
        self.last_frame, self.blocked_until, self.held = None, -1e9, False

    def frame(self, now, why):
        self.last_frame = now
        if why:
            self.blocked_until = now + self.clear_for

    def stop_reason(self, text):
        self.held = "camera" in (text or "")

    def looking(self, now):
        return (self.last_frame is not None and now - self.last_frame <= self.stale
                and now >= self.blocked_until and not self.held)


def outline_cells(x, y, yaw, margin=SEEN_MARGIN):
    """SEEN_CELL cells covered by the cart outline (+ margin) at (x, y, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    out = set()
    for bx in np.arange(-FOOT_X - margin, FOOT_X + margin + 1e-6, SEEN_CELL / 2):
        for by in np.arange(-FOOT_Y - margin, FOOT_Y + margin + 1e-6, SEEN_CELL / 2):
            out.add((int(math.floor((x + c * bx - s * by) / SEEN_CELL)),
                     int(math.floor((y + s * bx + c * by) / SEEN_CELL))))
    return out


def unseen_cells(seen, route, yaw0, step=0.1):
    """How many cells the outline sweeps along route (the cart backing from route[0] to route[-1], keeping the
    heading it drove forward with) that are not in seen. Cells under the cart where it stands now don't count."""
    here = outline_cells(route[0][0], route[0][1], yaw0)
    swept = set()
    for k in range(1, len(route)):
        (x0, y0), (x1, y1) = route[k - 1], route[k]
        hyaw = math.atan2(y0 - y1, x0 - x1)
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        for t in np.linspace(0, 1, n + 1)[1:]:
            swept |= outline_cells(x0 + t * (x1 - x0), y0 + t * (y1 - y0), hyaw)
    return len(swept - here - seen)


def straight_back_plan(cm, x, y, yaw, max_dist=REVERSE_MAX, step=0.1):
    """Straight back from (x, y, yaw) to the first point with room to turn: (route, length) or None."""
    route, d = [(x, y)], step
    while d <= max_dist + 1e-6:
        px, py = x - d * math.cos(yaw), y - d * math.sin(yaw)
        if clear_at(cm, px, py) < PASS_HALF:
            return None
        route.append((px, py))
        if clear_at(cm, px, py) >= TURN_RADIUS + 0.05:
            return route, d
        d += step
    return None


def load_seen(path, max_age=7200.0):
    try:
        d = np.load(path)
        if time.time() - float(d["t"]) < max_age and str(d["slam"]) == slam_session():
            return set(map(tuple, d["cells"].tolist()))
    except (OSError, ValueError, KeyError):
        pass
    return set()


def save_seen(path, seen, where):
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp.npz"
        np.savez(tmp, t=time.time(), slam=SLAM_SESSION, cells=np.array(sorted(seen), dtype=np.int32).reshape(-1, 2), where=where)
        os.replace(tmp, path)
    except OSError:
        pass


def back_out_plan(cm, trail, x, y, max_dist=REVERSE_MAX):
    """The way back along the trail from the cart at (x, y) (it must be on the trail's end, within 0.3 m) to the
    nearest earlier trail point with room to turn (TURN_RADIUS + 5 cm), at most max_dist along the trail:
    ([(x, y) from the cart back to that point], length) or None."""
    if len(trail) < 2 or math.hypot(trail[-1][0] - x, trail[-1][1] - y) > 0.3:
        return None
    route, length = [(x, y)], 0.0
    for px, py in reversed(trail[:-1]):
        length += math.hypot(px - route[-1][0], py - route[-1][1])
        route.append((px, py))
        if length > max_dist:
            return None
        if clear_at(cm, px, py) < PASS_HALF:
            return None   # the trail goes through a spot the map now shows too narrow: don't
        if clear_at(cm, px, py) >= TURN_RADIUS + 0.05:
            return route, length
    return None


def reverse_cmd(route, x, y, yaw, look=REVERSE_LOOK, speed=REVERSE_SPEED, max_turn=REVERSE_TURN):
    """Pure pursuit backwards along route (from the cart toward its end): (v < 0, w, distance off the route)."""
    pts = np.asarray(route, float)
    d = np.hypot(pts[:, 0] - x, pts[:, 1] - y)
    i = int(np.argmin(d))
    off = float(d[i])
    j = i
    while j < len(pts) - 1 and math.hypot(pts[j, 0] - x, pts[j, 1] - y) < look:
        j += 1
    gx, gy = pts[j]
    c, s = math.cos(yaw), math.sin(yaw)
    bx, by = c * (gx - x) + s * (gy - y), -s * (gx - x) + c * (gy - y)   # target in the cart frame (bx < 0: behind)
    l2 = max(bx * bx + by * by, 1e-6)
    v = -speed
    w = max(-max_turn, min(max_turn, v * 2.0 * by / l2))
    if bx > 0.05:   # target ahead of the axle: never happens on a trail driven forward; do not chase it
        v, w = 0.0, 0.0
    return v, w, off


def lane_lethal(layers, ox, oy, oyaw, sign, dist, margin=0.05):
    """First lethal cell of the costmap layers {name: OccupancyGrid in odom} in the lane the cart sweeps driving
    straight dist m forward (sign +1) or back (-1), its width + margin each side, the cart at (ox, oy, oyaw) in
    odom. Only cells beyond the front (back) edge count: something beside or behind the cart is not in the way.
    Returns (layer names, distance from that edge) of the nearest, or None if the lane is clear."""
    best, names = None, []
    c, s = math.cos(oyaw), math.sin(oyaw)
    for name, m in layers.items():
        g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        ys, xs = np.nonzero(g >= 100)
        if not len(xs):
            continue
        res, o = m.info.resolution, m.info.origin.position
        wx, wy = o.x + (xs + 0.5) * res - ox, o.y + (ys + 0.5) * res - oy
        ahead = sign * (c * wx + s * wy) - FOOT_X     # distance past the edge we drive toward
        by = -s * wx + c * wy
        hit = (ahead > -res) & (ahead <= dist + margin) & (np.abs(by) <= FOOT_Y + margin)
        if hit.any():
            d = float(max(ahead[hit].min(), 0.0))
            if best is None or d < best - 1e-6:
                best, names = d, [name]
            elif abs(d - best) <= res:
                names.append(name)
    return None if best is None else (" + ".join(names), best)


def outline_distance(bx, by):
    """Distance (m) from points in base_link to the cart outline rectangle; 0 inside it."""
    dx = np.maximum(np.abs(bx) - FOOT_X, 0.0)
    dy = np.maximum(np.abs(by) - FOOT_Y, 0.0)
    return np.hypot(dx, dy)


def side_name(bx, by):
    """Which part of the outline a point in base_link is next to: 'front-left corner', 'right side', ..."""
    fb = "front" if bx > FOOT_X else "back" if bx < -FOOT_X else ""
    lr = "left" if by > FOOT_Y else "right" if by < -FOOT_Y else ""
    if fb and lr:
        return f"{fb}-{lr} corner"
    if fb:
        return f"{fb} edge"
    if lr:
        return f"{lr} side"
    return "cart (inside the outline)"


def nearest_lethal(layers, ox, oy, oyaw, search=STUCK_SEARCH):
    """Nearest lethal cell (value 100) of the given costmap layers {name: OccupancyGrid in the odom frame} to the
    cart outline, the cart at (ox, oy, oyaw) in odom. Returns (bx, by, distance, [layer names marking it]) with
    bx, by the cell in base_link, or None if no layer has one within search m of the outline."""
    best = None
    hits = {}
    for name, m in layers.items():
        g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        ys, xs = np.nonzero(g >= 100)
        if not len(xs):
            continue
        res, o = m.info.resolution, m.info.origin.position
        wx, wy = o.x + (xs + 0.5) * res - ox, o.y + (ys + 0.5) * res - oy
        c, s = math.cos(oyaw), math.sin(oyaw)
        bx, by = c * wx + s * wy, -s * wx + c * wy
        d = outline_distance(bx, by)
        keep = d <= search
        if not keep.any():
            continue
        bx, by, d = bx[keep], by[keep], d[keep]
        hits[name] = (bx, by, res)
        i = int(np.argmin(d))
        if best is None or d[i] < best[2]:
            best = (float(bx[i]), float(by[i]), float(d[i]))
    if best is None:
        return None
    names = [n for n, (bx, by, res) in hits.items()
             if (np.hypot(bx - best[0], by - best[1]) <= 1.5 * res).any()]   # layers that mark that spot
    return best[0], best[1], best[2], names


REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STOP_FLAG = os.path.join(REPO, ".stop_isaac")  # tools/isaac_autostop.py in Isaac watches for this file


def save_map(nav, name):
    """Save SLAM's map as maps/<name>.yaml/.pgm (never over an existing one). Returns the path or None."""
    base, n = os.path.join(REPO, "maps", name), 1
    while os.path.exists(base + ".yaml"):
        n += 1
        base = os.path.join(REPO, "maps", f"{name}_{n}")
    os.makedirs(os.path.dirname(base), exist_ok=True)
    for attempt in range(3):
        r = subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", base,
                            "--ros-args", "-p", "save_map_timeout:=10.0"], capture_output=True, text=True)
        if os.path.exists(base + ".yaml") and os.path.exists(base + ".pgm"):
            nav.info(f"map saved: {base}.yaml")
            return base
        nav.warn(f"map_saver try {attempt + 1} failed:\n{r.stdout[-500:]}{r.stderr[-500:]}")
        time.sleep(5)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="explored", help="map file name in maps/ (default: explored)")
    ap.add_argument("--max-hours", type=float, default=3.0, help="give up after this many hours (default 3)")
    ap.add_argument("--no-stop", action="store_true", help="do not ask Isaac to stop after saving")
    a = ap.parse_args()
    rclpy.init(args=["--ros-args", "-p", f"use_sim_time:={SIM_TIME}"])
    explorer = Explorer()
    t0 = time.monotonic()
    try:
        why = explorer.run(a.max_hours)
    except KeyboardInterrupt:
        explorer.cancelTask()
        explorer.save_memory()
        return  # stopped by hand: save by hand if wanted
    explorer.cancelTask()
    explorer.save_memory()
    saved = save_map(explorer, a.name)
    note = (f"exploration {why} after {(time.monotonic() - t0) / 60:.0f} min; "
            + (f"map saved as {saved}.yaml" if saved else "SAVING THE MAP FAILED (save it by hand before stopping)"))
    explorer.info(note)
    with open(os.path.join(REPO, "maps", "explore_log.txt"), "a") as f:
        f.write(time.strftime("%Y-%m-%d %H:%M  ") + note + "\n")
    if saved and not a.no_stop:
        with open(STOP_FLAG, "w") as f:
            f.write(note + "\n")
        explorer.info("asked Isaac to stop the sim (needs tools/isaac_autostop.py running in Isaac)")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
