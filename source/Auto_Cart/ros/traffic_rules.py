"""The cart's traffic rules: what to do when the way is blocked (used by ros/run_scenario.py).

Agreed rules (see the "Cart traffic rules" doc):
  - drive the planned route, keeping to the right of aisles where there is room (best effort)
  - the safety zones in nav2.yaml (collision monitor) slow the cart at 3 m and stop it at 0.5 m; that part runs
    on its own, fast, below these rules
  - blocked (stopped with something on the route ahead): wait. When the route ahead is clear again, go on
  - blocked WAIT_FIRST s (10): look for another route that keeps clear of the blocker; take it if it is at most
    MAX_DETOUR (2) times as long as what was left of the old one
  - blocked ANY_ROUTE_AFTER s (60): take any other route, however long
  - blocked that long and no other route at all: send an error ("needs a human"; to the UI later, events.log now)
    and keep waiting
  - if the new route starts behind the cart, back up first (BACKUP m) to get room to turn

How it is done: instead of Nav2's own goToPose (which re-plans by itself every second and would steer around a
person at once, or push on), the route is planned once with the planner (getPath) and driven with the controller
(followPath). This code watches the cart and the global costmap, and decides when to wait, re-plan or back up.
Every decision is printed and written to the run's events.log.
"""
import math
import time

import numpy as np
import rclpy
from nav2_simple_commander.robot_navigator import TaskResult
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import LaserScan, PointCloud2
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

WAIT_FIRST = 10.0        # s blocked before looking for another route
MAX_DETOUR = 2.0         # another route may be this many times as long as what was left (until ANY_ROUTE_AFTER)
ANY_ROUTE_AFTER = 60.0   # s blocked after which any other route is taken
RECHECK = 5.0            # s between looks for another route while blocked
CLEAR_FOR = 2.0          # s the route ahead must stay clear before driving on
STILL_SPEED = 0.03       # m/s, slower than this counts as stopped
STILL_FOR = 1.0          # s stopped (while not at the goal) before counting as blocked
LOOK_AHEAD = 4.0         # m of route ahead checked for blockers while stopped
LOOK_DRIVING = 3.0       # m of route ahead checked while driving
PASS_GAP = 0.5           # m the cart keeps from people/new things beside it when passing (agreed rule)
PATH_CLEARANCE = 0.42 + PASS_GAP  # m, a new obstacle closer than this to the route's center line is in the way
DETOUR_MARGIN = 0.15     # m more for a route around a blocker: the corners swing out while it turns past it
AVOID_BLOCKER = PATH_CLEARANCE  # m, another route must keep its center line this far from the blocker
KEEP_RIGHT = 0.25        # m, the most the route is moved to the right of its planned line
KEEP_RIGHT_MAX_COST = 60  # published costmap value (0..100) the moved route may reach; 99 = touching
GIVE_UP_AFTER_HELP = 30.0  # s, in tests: after calling a human, wait this long, then end the leg ("needed a human")
MOVING_SPEED = 0.3       # m/s: a blocker whose middle moves faster than this is moving (person walking, forklift)
MOVED_AT_LEAST = 0.4     # m its middle must have moved in the last 3 s to count as moving
GAP_TO_TURN = 1.9        # m from the cart's center to the blocker before turning away on another route (the stop
                         # zone reaches 1.3 m ahead: a blocker in it freezes turning too)
STILL_BEFORE_REROUTE = 5.0  # s a blocker must have stood still before another route is looked for: a moving one
                         # is waited for (it will pass), not driven around
STUCK_FOR = 5.0          # s standing still with nothing new in the way: stuck (e.g. no room to turn): unstick
UNSTICK_BACKUP = 0.5     # m to back up to get room to turn
BACKUP = 0.8             # m to back up when the new route starts behind the cart
BACKUP_SPEED = 0.3       # m/s backing up (the hard stop zone still covers 0.95 m behind the center)
TF_ERROR = 102           # FollowPath error_code: no transform (a late map -> odom), not a reason to give up
LETHAL = 99              # published costmap: 100 = obstacle, 99 = cart center would touch it


class TripStopped(Exception):
    """Raised inside Driver.spin() when should_stop() says the trip was ended from outside (Cancel, STOP, e-stop)."""


class NeedsHuman(Exception):
    """Raised by a prepare_path hook when the cart cannot take the route at all (no room to turn, no safe way back)."""


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def length(pts):
    return float(np.sum(np.hypot(*np.diff(pts, axis=0).T))) if len(pts) > 1 else 0.0


class Costmap:
    """The global costmap (static map + what the lidar and camera see now), as numpy."""

    def __init__(self, nav):
        self.grid = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        nav.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.on_grid, qos)

    def on_grid(self, msg):
        i = msg.info
        self.res, self.ox, self.oy = i.resolution, i.origin.position.x, i.origin.position.y
        self.grid = np.array(msg.data, dtype=np.int16).reshape(i.height, i.width)

    def cost(self, x, y):
        """Cost at a map point (0..100, -1 unknown); outside the map counts as an obstacle."""
        r, c = int((y - self.oy) / self.res), int((x - self.ox) / self.res)
        if 0 <= r < self.grid.shape[0] and 0 <= c < self.grid.shape[1]:
            return int(self.grid[r, c])
        return 100

    def obstacles_near(self, pts, dist):
        """Obstacle cells (cost 100) within dist of any of the points: list of (x, y)."""
        if self.grid is None or len(pts) == 0:
            return []
        lo, hi = pts.min(axis=0) - dist, pts.max(axis=0) + dist
        r0, c0 = max(int((lo[1] - self.oy) / self.res), 0), max(int((lo[0] - self.ox) / self.res), 0)
        r1, c1 = int((hi[1] - self.oy) / self.res) + 1, int((hi[0] - self.ox) / self.res) + 1
        rr, cc = np.nonzero(self.grid[r0:r1, c0:c1] >= 100)
        if len(rr) == 0:
            return []
        cells = np.column_stack([self.ox + (cc + c0 + 0.5) * self.res, self.oy + (rr + r0 + 0.5) * self.res])
        d = np.min(np.hypot(cells[:, None, 0] - pts[None, :, 0], cells[:, None, 1] - pts[None, :, 1]), axis=1)
        return [tuple(p) for p in cells[d < dist]]


class Driver:
    """Drives one leg (to a goal pose) by the traffic rules."""

    def __init__(self, nav, log):
        self.nav, self.log = nav, log  # log(text): print + events.log
        self.costmap = Costmap(nav)
        self.static = None  # obstacles of the saved map, to tell new things (people, boxes) from walls
        self.speed = self.turn = 0.0
        nav.create_subscription(Odometry, "/odom", self.on_odom, 10)
        # what the collision monitor sees (to explain a freeze): lidar and the remembered costmap points
        self.sources = {}
        nav.create_subscription(LaserScan, "/scan", lambda m: self.sources.__setitem__("lidar", m), 5)
        nav.create_subscription(PointCloud2, "/costmap_points", lambda m: self.sources.__setitem__("memory", m), 5)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        nav.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.follow_from = (1e9, 1e9)
        self.hist = []  # (time, middle of the blocker) to tell moving things from standing ones
        self.tick = lambda: None  # called often while driving (run_scenario logs belief.csv with it)
        self.stats = {"waits": 0, "reroutes": 0, "backups": 0, "help": 0, "waited_s": 0.0}
        # Real cart (ros/goto_ab.py) sets these; the sim keeps the defaults, so run_scenario.py behaves as before.
        self.should_stop = None          # callable: True -> spin() raises TripStopped
        # reverse_ok(dist) -> (ok, why): may the cart back up dist m straight back from here? None = always (sim).
        # The real cart allows it only over floor its front camera has seen (ros/goto_ab.py).
        self.reverse_ok = None
        self.backup_speed = BACKUP_SPEED
        self.backup_fn = None            # backup_fn(dist): the real cart's own slow, lane-checked straight move
        self.clear_costmap_ok = True     # False: never clear the local costmap (real cart: it remembers table tops)
        self._held_why = ""
        self.held = None                 # callable: a reason (non-empty) while the safety chain holds all motion (camera covered,
                                         # front stop): the cart waits; that is not "stuck" and not a failure
        # prepare_path(path) -> True if it moved the cart first (then the route is planned again from there).
        # The real cart: no room to turn on the spot and the route starts behind -> drive ahead to a spot with room,
        # or back out over camera-seen floor, or raise NeedsHuman. None = nothing (sim).
        self.prepare_path = None
        self.map_msg = None
        self.give_up_after_help = GIVE_UP_AFTER_HELP

    def on_odom(self, msg):
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.turn = abs(msg.twist.twist.angular.z)

    def on_map(self, msg):
        self.map_msg = msg
        i = msg.info
        self.static = (np.array(msg.data, dtype=np.int16).reshape(i.height, i.width) >= 65,
                       i.resolution, i.origin.position.x, i.origin.position.y)

    def is_static(self, x, y):
        """Is (x, y) a wall/rack of the saved map (within 2 cells)? Those never 'block': the route was planned
        around them. Only new things (people, forklifts, boxes) do."""
        if self.static is None:
            return False
        occ, res, ox, oy = self.static
        r, c = int((y - oy) / res), int((x - ox) / res)
        k = 6  # 0.3 m: the lidar sees racks a little off from where the map has them
        r0, c0 = max(r - k, 0), max(c - k, 0)
        return bool(occ[r0:r + k + 1, c0:c + k + 1].any())

    # ---- helpers ----------------------------------------------------------------------------------------------
    def now(self):
        return self.nav.get_clock().now().nanoseconds / 1e9

    def spin(self, s=0.1):
        rclpy.spin_once(self.nav, timeout_sec=s)
        self.tick()
        if self.should_stop is not None and self.should_stop():
            raise TripStopped()

    def pose(self):
        try:
            tf = self.nav.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        except Exception:
            return None
        return tf.translation.x, tf.translation.y, yaw_of(tf.rotation)

    @staticmethod
    def points(path):
        return np.array([[p.pose.position.x, p.pose.position.y] for p in path.poses])

    def ahead(self, pts, xy):
        """Index of the route point nearest the cart, and the route from there on."""
        i = int(np.argmin(np.hypot(pts[:, 0] - xy[0], pts[:, 1] - xy[1])))
        return i, pts[i:]

    def blocker(self, pts, xy, look=LOOK_AHEAD):
        """A new obstacle on the next `look` m of the route: its (x, y), or None."""
        if self.costmap.grid is None:
            return None
        _, rest = self.ahead(pts, xy)
        cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(rest, axis=0).T))]) if len(rest) > 1 else [0.0]
        near = rest[np.asarray(cum) <= look]
        cells = [c for c in self.costmap.obstacles_near(near, PATH_CLEARANCE) if not self.is_static(*c)]
        if not cells:
            return None
        return min(cells, key=lambda c: math.dist(c, xy))

    def why_stuck(self, pts, pose):
        """What might hold the cart: its heading vs the route, its motion, and obstacles in the safety zones
        (ros/config/nav2.yaml: stop 0.5 m ahead / 0.1 m beside / 0.15 m behind; near 2.5 m; far 5 m)."""
        if pose is None:
            return "no pose"
        i, rest = self.ahead(pts, pose[:2])
        k = min(10, len(rest) - 1)
        head = math.atan2(rest[k][1] - rest[0][1], rest[k][0] - rest[0][0]) if k > 0 else pose[2]
        turn = math.degrees((head - pose[2] + math.pi) % (2 * math.pi) - math.pi)
        txt = (f"cart at ({pose[0]:.1f}, {pose[1]:.1f}) facing {math.degrees(pose[2]):.0f} deg, route starts "
               f"{turn:+.0f} deg from that, {math.dist(pose[:2], rest[0]):.2f} m from the cart; speed "
               f"{self.speed:.2f} m/s, turning {self.turn:.2f} rad/s.")
        cells = self.costmap.obstacles_near(np.array([pose[:2]]), 6.5)
        if not cells:
            return txt + " Nothing within 6.5 m in the costmap."
        c, s_ = math.cos(-pose[2]), math.sin(-pose[2])
        zones = {"STOP": (1.30, -0.95, 0.52), "near": (3.30, -0.95, 0.67), "far": (5.80, -0.95, 0.77)}
        found = []
        for zname, (front, back, side) in zones.items():
            inside = []
            for x, y in cells:
                dx, dy = x - pose[0], y - pose[1]
                lx, ly = c * dx - s_ * dy, s_ * dx + c * dy
                if back <= lx <= front and abs(ly) <= side:
                    inside.append((lx, ly, x, y))
            if inside:
                lx, ly, x, y = min(inside, key=lambda q: math.hypot(q[0], q[1]))
                kind = "map wall/rack" if self.is_static(x, y) else "NEW thing"
                found.append(f"{zname} zone: {len(inside)} cells, nearest {kind} at ({x:.1f}, {y:.1f}), "
                             f"{lx:+.1f} m ahead {ly:+.1f} m left")
        return (txt + (" In the zones (global costmap): " + "; ".join(found) if found else " Zones empty.")
                + " " + self.monitor_view())

    def monitor_view(self):
        """Points of the collision monitor's sources inside the cart outline (+2 cm: that freezes ALL motion) and
        in the stop zone, in base_link."""
        out = []
        for name, msg in self.sources.items():
            try:
                tf = self.nav.tf_buffer.lookup_transform("base_link", msg.header.frame_id, rclpy.time.Time()).transform
            except Exception as e:
                out.append(f"{name}: no tf ({e.__class__.__name__})")
                continue
            if isinstance(msg, LaserScan):
                r = np.array(msg.ranges)
                a = msg.angle_min + msg.angle_increment * np.arange(len(r))
                ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
                xy = np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])
            else:
                from sensor_msgs_py import point_cloud2
                xy = np.array([[p[0], p[1]] for p in point_cloud2.read_points(msg, ("x", "y"), skip_nans=True)])
                if len(xy) == 0:
                    xy = np.zeros((0, 2))
            yaw = yaw_of(tf.rotation)
            c, s_ = math.cos(yaw), math.sin(yaw)
            bx = tf.translation.x + c * xy[:, 0] - s_ * xy[:, 1]
            by = tf.translation.y + s_ * xy[:, 0] + c * xy[:, 1]
            inside = int(np.sum((np.abs(bx) <= 0.82) & (np.abs(by) <= 0.44)))
            stop = int(np.sum((bx <= 1.30) & (bx >= -0.95) & (np.abs(by) <= 0.52)))
            near = int(np.sum((bx <= 3.30) & (bx >= -0.95) & (np.abs(by) <= 0.67)))
            msg_txt = f"{name}: {inside} pts INSIDE the cart outline, {stop} in stop zone, {near} in near zone"
            if inside:
                k = int(np.argmin(np.hypot(bx, by)))
                msg_txt += f" (one at {bx[k]:+.2f}, {by[k]:+.2f} in cart frame)"
            out.append(msg_txt)
        return "Collision monitor sees: " + "; ".join(out) if out else "Collision monitor sources: none received"

    def middle(self, b):
        """Middle of the new obstacle around point b (its costmap cells within 1.5 m)."""
        cells = [c for c in self.costmap.obstacles_near(np.array([b]), 1.5) if not self.is_static(*c)]
        return tuple(np.mean(cells, axis=0)) if cells else tuple(b)

    def moving(self, b):
        """Is the blocker at b moving? Compares its middle with the last few seconds."""
        now, mid = self.now(), self.middle(b)
        self.hist = [(t, m) for t, m in self.hist if now - t < 3.0 and math.dist(m, mid) < 4.0] + [(now, mid)]
        # a standing person's blob jitters by 10-30 cm as the lidar sees other sides of it: count only real walking
        return any(math.dist(m, mid) > MOVED_AT_LEAST and math.dist(m, mid) / (now - t) > MOVING_SPEED
                   for t, m in self.hist[:-1] if now - t > 1.0)

    def keep_right(self, path):
        """Move the route up to KEEP_RIGHT to its right where the costmap leaves room (best effort)."""
        pts = self.points(path)
        if len(pts) < 5 or self.costmap.grid is None:
            return path
        d = np.gradient(pts, axis=0)
        d /= np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)[:, None]
        right = np.column_stack([d[:, 1], -d[:, 0]])
        shift = np.zeros(len(pts))
        for k, (p, n) in enumerate(zip(pts, right)):
            for s in np.arange(KEEP_RIGHT, 0.0, -0.05):
                if all(0 <= self.costmap.cost(*(p + n * u)) <= KEEP_RIGHT_MAX_COST for u in (s, s * 0.5)):
                    shift[k] = s
                    break
        # no shift near the start and the goal (exact parking), and change it gently along the route
        ramp = np.minimum(1.0, np.minimum(np.arange(len(pts)), np.arange(len(pts))[::-1]) * 0.05 / 1.5)
        shift = np.minimum(shift, ramp * KEEP_RIGHT)
        k = 15
        shift = np.convolve(np.pad(shift, k, mode="edge"), np.ones(2 * k + 1) / (2 * k + 1), mode="same")[k:-k]
        out = Path()
        out.header = path.header
        for p, n, s in zip(path.poses, right, shift):
            p.pose.position.x += float(n[0] * s)
            p.pose.position.y += float(n[1] * s)
            out.poses.append(p)
        return out

    def plan(self, goal_pose):
        path = self.nav.getPath(goal_pose, goal_pose, use_start=False)  # start = where the cart is
        return path if path is not None and len(path.poses) > 1 else None

    def is_held(self):
        """The safety chain holds all motion (held() gives the reason). Logged once per hold."""
        why = self.held() if self.held is not None else ""
        if why and why != self._held_why:
            self.log(f"waiting: {why}")
        self._held_why = why or ""
        return bool(why)

    def wait_unheld(self, end):
        while self.is_held() and time.monotonic() < end:
            self.spin(0.2)

    def last_error(self):
        """error_code of the last finished Nav2 task (FollowPath: 102 = TF_ERROR), or None."""
        try:
            return self.nav.result_future.result().result.error_code
        except Exception:
            return None

    def may_reverse(self, dist):
        if self.reverse_ok is None:
            return True, ""
        return self.reverse_ok(dist)

    def back_up(self, dist, allowance):
        if self.backup_fn is not None:
            self.backup_fn(dist)
            return
        self.nav.backup(backup_dist=dist, backup_speed=self.backup_speed,
                        time_allowance=max(allowance, int(dist / self.backup_speed * 3)))
        while not self.nav.isTaskComplete():
            self.spin(0.1)

    def follow(self, path, goal_pose=None):
        """Drive path with the controller. Returns the path actually driven: with a prepare_path hook that moved
        the cart first, a fresh route from where it is then."""
        if self.prepare_path is not None and goal_pose is not None:
            for _ in range(2):
                if not self.prepare_path(path):
                    break
                fresh = self.plan(goal_pose)
                if fresh is None:
                    raise NeedsHuman("no route from where the cart got to")
                path = self.keep_right(fresh)
        p = self.pose()
        self.follow_from = p[:2] if p else (1e9, 1e9)
        self.nav.followPath(path)
        return path

    def unstick(self, name):
        """Back up a little to get room to turn (if nothing is right behind)."""
        p = self.pose()
        if p is None or (self.reverse_ok is None and not hasattr(self.nav, "backup")):
            return
        behind = (p[0] - 1.3 * math.cos(p[2]), p[1] - 1.3 * math.sin(p[2]))
        if self.costmap.grid is not None and self.costmap.cost(*behind) >= 99:
            self.log(f"to {name}: no room behind to back up either")
            return
        if self.clear_costmap_ok:
            self.log(f"to {name}: clearing the local costmap (stale marks can freeze the safety check)")
            try:
                self.nav.clearLocalCostmap()
            except Exception as e:
                self.log(f"  could not clear it: {e}")
            self.spin(1.0)
        ok, why = self.may_reverse(UNSTICK_BACKUP)
        if not ok:
            self.log(f"to {name}: not backing up ({why})")
            return
        self.log(f"to {name}: backing up {UNSTICK_BACKUP} m to get room to turn")
        self.stats["backups"] += 1
        self.back_up(UNSTICK_BACKUP, 15)

    # ---- one leg ------------------------------------------------------------------------------------------------
    def drive(self, name, goal_pose, timeout):
        """Returns 'reached', 'failed', 'needed a human' or 'timed out'."""
        end = time.monotonic() + timeout
        for _ in range(50):  # costmap and map need to have arrived
            if self.costmap.grid is not None:
                break
            self.spin(0.2)
        path = self.plan(goal_pose)
        if path is None:
            self.log(f"to {name}: no route at all from here; needs a human (ERROR)")
            self.stats["help"] += 1
            return "failed"
        path = self.keep_right(path)
        pts = self.points(path)
        self.log(f"to {name}: route {length(pts):.1f} m")
        path = self.follow(path, goal_pose)
        pts = self.points(path)
        still_since, fails, last_pass_check, late_pose = None, 0, -1e9, 0
        while time.monotonic() < end:
            self.spin(0.1)
            if self.nav.isTaskComplete():
                r = self.nav.getResult()
                if r == TaskResult.SUCCEEDED:
                    return "reached"
                pose = self.pose()
                if pose and math.dist(pose[:2], pts[-1]) < 0.3:
                    return "reached"
                if pose and self.blocker(pts, pose[:2]) is not None:
                    self.log(f"to {name}: controller stopped ({getattr(r, 'name', r)}) with something in the way")
                    res = self.blocked(name, goal_pose, pts, end)
                elif self.is_held() or (self.last_error() == TF_ERROR and late_pose < 20):
                    # not the route's fault: the safety chain holds all motion (wait until it lets go), or a late
                    # map -> odom on the busy computer. Plan again from here; no failure counted, no unstick.
                    if not self.is_held():
                        late_pose += 1
                    why = "the safety checks hold the cart" if self.is_held() else "the cart's position came late"
                    self.log(f"to {name}: controller stopped ({why}); going on when it can")
                    self.wait_unheld(end)
                    fresh = self.plan(goal_pose)
                    res = (path, pts) if fresh is None else (lambda f: (f, self.points(f)))(self.keep_right(fresh))
                else:  # failed for another reason: plan a fresh route from here
                    fails += 1
                    self.log(f"to {name}: controller stopped ({getattr(r, 'name', r)}); planning again ({fails}). "
                             + self.why_stuck(pts, pose))
                    if pose and math.dist(pose[:2], self.follow_from) < 0.3:
                        self.unstick(name)
                    if fails > 5:
                        self.log(f"to {name}: ERROR keeps failing: needs a human")
                        self.stats["help"] += 1
                        return "failed"
                    fresh = self.plan(goal_pose)
                    if fresh is None:
                        self.spin(2.0)
                        res = path, pts
                    else:
                        fresh = self.keep_right(fresh)
                        res = fresh, self.points(fresh)
            else:
                pose = self.pose()
                if pose is None:
                    continue
                if self.is_held():
                    # held by the camera (covered, something at the lens): nothing may drive while it says
                    # "waiting", so stop the controller, wait, then plan again from here (not stuck, no failure)
                    still_since = None
                    self.nav.cancelTask()
                    self.wait_unheld(end)
                    if self.is_held():
                        break   # timed out while held
                    fresh = self.plan(goal_pose)
                    if fresh is not None:
                        path = self.keep_right(fresh)
                    path = self.follow(path, goal_pose)
                    pts = self.points(path)
                    continue
                if self.speed < STILL_SPEED and self.turn < 0.05 and math.dist(pose[:2], pts[-1]) > 0.5:
                    still_since = still_since or self.now()
                    if self.now() - still_since < STILL_FOR:
                        continue
                    if self.blocker(pts, pose[:2]) is None:
                        if self.now() - still_since < STUCK_FOR:
                            continue  # stopped for another reason (starting up, about to turn)
                        # standing still, nothing new in the way, Nav2 still trying: no room to turn, most likely
                        self.nav.cancelTask()
                        self.log(f"to {name}: STUCK for {STUCK_FOR:.0f} s with nothing in the way. "
                                 + self.why_stuck(pts, pose))
                        fails += 1
                        if fails > 5:
                            self.log(f"to {name}: ERROR keeps getting stuck: needs a human")
                            self.stats["help"] += 1
                            return "failed"
                        self.unstick(name)
                        fresh = self.plan(goal_pose)
                        if fresh is None:
                            continue
                        fresh = self.keep_right(fresh)
                        still_since = None
                        path = self.follow(fresh, goal_pose)
                        pts = self.points(path)
                        continue
                    self.nav.cancelTask()
                    res = self.blocked(name, goal_pose, pts, end)
                else:
                    still_since = None
                    # something new within 50 cm of the route ahead (person beside the aisle, someone coming):
                    # pass with 50 cm if a route allows it, else stop and wait (the rules in blocked())
                    if self.now() - last_pass_check < 1.0:
                        continue
                    last_pass_check = self.now()
                    b = self.blocker(pts, pose[:2], LOOK_DRIVING)
                    if b is None:
                        self.hist = []
                        continue
                    if self.moving(b):
                        self.log(f"to {name}: something MOVING at ({b[0]:.1f}, {b[1]:.1f}) on the route: stopping to "
                                 f"let it pass")
                        self.nav.cancelTask()
                        res = self.blocked(name, goal_pose, pts, end)
                    else:
                        passing = self.pass_route(goal_pose, pts, pose, b)
                        if passing is not None:
                            self.log(f"to {name}: something at ({b[0]:.1f}, {b[1]:.1f}) near the route; passing it "
                                     f"with at least {100 * PASS_GAP:.0f} cm")
                            res = passing
                        else:
                            self.log(f"to {name}: something at ({b[0]:.1f}, {b[1]:.1f}) and no room to pass with "
                                     f"{100 * PASS_GAP:.0f} cm: stopping")
                            self.nav.cancelTask()
                            res = self.blocked(name, goal_pose, pts, end)
            if res in ("timed out", "failed", "needed a human"):
                return res
            path, pts = res
            still_since = None
            path = self.follow(path, goal_pose)
            pts = self.points(path)
        self.nav.cancelTask()
        return "timed out"

    def blocked(self, name, goal_pose, pts, end):
        """Wait, then look for another route. Returns (path, points) to drive on, or 'timed out' / 'failed'."""
        t0 = self.now()
        pose = self.pose()
        b = self.blocker(pts, pose[:2]) if pose else None
        where = f" by something at ({b[0]:.1f}, {b[1]:.1f}), {math.dist(b, pose[:2]):.1f} m away" if b else ""
        self.log(f"to {name}: BLOCKED{where}; waiting (up to {WAIT_FIRST:.0f} s before looking for another route)")
        self.stats["waits"] += 1
        blocker_at = b
        clear_since, last_look, helped, last_moved, said_moving = None, -1e9, None, -1e9, False
        while time.monotonic() < end:
            self.spin(0.1)
            if helped is not None and self.now() - t0 > helped + self.give_up_after_help:
                self.log(f"to {name}: no one came for {self.give_up_after_help:.0f} s; giving up this leg")
                return "needed a human"
            pose = self.pose()
            if pose is None:
                continue
            waited = self.now() - t0
            b = self.blocker(pts, pose[:2])
            if b is not None:
                blocker_at, clear_since = b, None
                if self.moving(b):
                    last_moved = self.now()
                    if not said_moving:
                        said_moving = True
                        self.log(f"to {name}: it is moving; waiting for it to pass (no other route while it moves)")
            else:
                clear_since = clear_since or self.now()
                if self.now() - clear_since >= CLEAR_FOR:
                    self.log(f"to {name}: way clear again after {waited:.0f} s; driving on")
                    self.stats["waited_s"] += waited
                    return self.remaining(pts, pose)
            still_for = self.now() - last_moved
            if waited >= WAIT_FIRST and self.now() - last_look >= RECHECK and \
                    (still_for >= STILL_BEFORE_REROUTE or waited >= ANY_ROUTE_AFTER):
                last_look = self.now()
                any_route = waited >= ANY_ROUTE_AFTER
                alt = self.other_route(goal_pose, pts, pose, blocker_at, any_route)
                if alt is not None:
                    self.stats["waited_s"] += waited
                    self.stats["reroutes"] += 1
                    return alt
                if any_route and helped is None:
                    helped = waited
                    self.stats["help"] += 1
                    self.log(f"to {name}: ERROR blocked for {waited:.0f} s and no other route: needs a human. "
                             f"Still waiting.")
        return "timed out"

    def remaining(self, pts, pose):
        """The old route from the cart on, as a Path."""
        i, _ = self.ahead(pts, pose[:2])
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.nav.get_clock().now().to_msg()
        from geometry_msgs.msg import PoseStamped
        rest = pts[i:]
        for k, p in enumerate(rest):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(p[0]), float(p[1])
            nxt = rest[min(k + 1, len(rest) - 1)] if k + 1 < len(rest) else p
            prv = rest[k - 1] if k > 0 else p
            yaw = math.atan2(nxt[1] - prv[1], nxt[0] - prv[0]) if len(rest) > 1 else pose[2]
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(ps)
        return path, rest

    def pass_route(self, goal_pose, pts, pose, b):
        """A route that keeps PATH_CLEARANCE from the new obstacle and is hardly longer: (path, points) or None."""
        alt = self.plan(goal_pose)
        if alt is None:
            return None
        alt = self.keep_right(alt)
        alt_pts = self.points(alt)
        cells = [c for c in self.costmap.obstacles_near(alt_pts[:80], PATH_CLEARANCE) if not self.is_static(*c)]
        left = length(self.ahead(pts, pose[:2])[1])
        if cells or length(alt_pts) > left + 5.0:
            return None
        return alt, alt_pts

    def plan_avoiding(self, start_xy, goal_pose, blocker_at):
        """Our own route search on the global costmap that keeps PATH_CLEARANCE from the blocker's cells (Nav2's
        planner only keeps the cart's own half width, so it squeezes past a person in the same aisle).
        Dijkstra on a 0.1 m grid, steps priced like NavFn (50 + 0.8 x cost). Returns a nav_msgs/Path or None."""
        cm = self.costmap
        if cm.grid is None:
            return None
        k = 2  # 0.05 m costmap cells -> 0.1 m search cells
        h, w = cm.grid.shape[0] // k, cm.grid.shape[1] // k
        g = cm.grid[:h * k, :w * k].reshape(h, k, w, k).max(axis=(1, 3)).astype(float)
        res = cm.res * k
        blocked = (g >= 99) | (g < 0)
        if blocker_at is not None:
            cells = [c for c in cm.obstacles_near(np.array([blocker_at]), 2.0) if not self.is_static(*c)]
            cells.append(tuple(blocker_at))  # always the blocker itself, even when it stands right by a rack
            keep = PATH_CLEARANCE + DETOUR_MARGIN
            rr = int(math.ceil(keep / res))
            yy, xx = np.mgrid[-rr:rr + 1, -rr:rr + 1]
            disk = (yy * yy + xx * xx) * res * res <= keep ** 2
            for x, y in cells:
                r, c = int((y - cm.oy) / res), int((x - cm.ox) / res)
                r0, r1, c0, c1 = max(r - rr, 0), min(r + rr + 1, h), max(c - rr, 0), min(c + rr + 1, w)
                blocked[r0:r1, c0:c1] |= disk[r0 - (r - rr):r1 - (r - rr), c0 - (c - rr):c1 - (c - rr)]
        step = (50.0 + 0.8 * np.clip(g, 0, 100) * 2.52) / 50.0  # published 0..100 -> costmap 0..252
        sr, sc = int((start_xy[1] - cm.oy) / res), int((start_xy[0] - cm.ox) / res)
        gx, gy = goal_pose.pose.position.x, goal_pose.pose.position.y
        gr, gc = int((gy - cm.oy) / res), int((gx - cm.ox) / res)
        if not (0 <= gr < h and 0 <= gc < w) or blocked[gr, gc] or not (0 <= sr < h and 0 <= sc < w):
            return None
        # the cart may stand in the inflated band by a wall: let it leave from where it is (30 cm, not into walls)
        e = 3
        r0, c0 = max(sr - e, 0), max(sc - e, 0)
        blocked[r0:sr + e + 1, c0:sc + e + 1] &= g[r0:sr + e + 1, c0:sc + e + 1] >= 100
        import heapq
        dist = np.full((h, w), np.inf)
        prev = {}
        dist[sr, sc] = 0.0
        q = [(math.hypot(gr - sr, gc - sc) * res, 0.0, sr, sc)]  # A*: straight-line distance as the guess
        nbr = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
        while q:
            _, d, r, c = heapq.heappop(q)
            if (r, c) == (gr, gc):
                break
            if d > dist[r, c]:
                continue
            for dr, dc, l in nbr:
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w and not blocked[nr, nc]:
                    nd = d + l * res * step[nr, nc]
                    if nd < dist[nr, nc]:
                        dist[nr, nc] = nd
                        prev[(nr, nc)] = (r, c)
                        heapq.heappush(q, (nd + math.hypot(gr - nr, gc - nc) * res, nd, nr, nc))
        if np.isinf(dist[gr, gc]):
            return None
        cellpath = [(gr, gc)]
        while cellpath[-1] != (sr, sc):
            cellpath.append(prev[cellpath[-1]])
        cellpath.reverse()
        xy = [(cm.ox + (c + 0.5) * res, cm.oy + (r + 0.5) * res) for r, c in cellpath]
        xy[0], xy[-1] = tuple(start_xy), (gx, gy)
        # smooth the staircase a little, then resample every 5 cm
        arr = np.array(xy)
        if len(arr) > 7:
            kern = np.ones(7) / 7
            sm = np.column_stack([np.convolve(np.pad(arr[:, i], 3, mode="edge"), kern, mode="valid") for i in (0, 1)])
            sm[0], sm[-1] = arr[0], arr[-1]
            arr = sm
        seg = np.hypot(*np.diff(arr, axis=0).T)
        sdist = np.concatenate([[0.0], np.cumsum(seg)])
        si = np.arange(0.0, sdist[-1], 0.05)
        dense = np.column_stack([np.interp(si, sdist, arr[:, 0]), np.interp(si, sdist, arr[:, 1])])
        dense = np.vstack([dense, arr[-1]])
        path, _ = self.remaining(dense, (dense[0][0], dense[0][1], 0.0))
        path.poses[-1].pose.orientation = goal_pose.pose.orientation
        return path

    def other_route(self, goal_pose, pts, pose, blocker_at, any_route):
        """A route that keeps 50 cm from the blocker (most often: another aisle). Use it if not too long. Backs up
        first when the new route starts behind the cart."""
        alt = self.plan_avoiding(pose[:2], goal_pose, blocker_at)
        if alt is None:
            self.log("  another route: none that keeps 50 cm from it")
            return None
        alt_pts = self.points(alt)
        left = length(self.ahead(pts, pose[:2])[1])
        new = length(alt_pts)
        if not any_route and new > MAX_DETOUR * max(left, 1.0):
            self.log(f"  another route: {new:.0f} m vs {left:.0f} m left, more than {MAX_DETOUR:.0f}x: keep waiting "
                     f"(any route is taken after {ANY_ROUTE_AFTER:.0f} s)")
            return None
        self.log(f"  RE-ROUTE: {new:.0f} m (the old route had {left:.0f} m left)")
        # new route starts behind the cart, or the blocker is so close it sits in the stop zone (then the cart
        # cannot even turn)? back up first
        k = min(5, len(alt_pts) - 1)
        head = math.atan2(alt_pts[k][1] - alt_pts[0][1], alt_pts[k][0] - alt_pts[0][0])
        back = BACKUP if abs((head - pose[2] + math.pi) % (2 * math.pi) - math.pi) > math.radians(100) else 0.0
        if blocker_at is not None:
            back = max(back, min(GAP_TO_TURN - math.dist(blocker_at, pose[:2]), 1.2))
        behind = (pose[0] - (0.8 + back) * math.cos(pose[2]), pose[1] - (0.8 + back) * math.sin(pose[2]))
        if back > 0.1:
            ok, why = self.may_reverse(back)
            if not ok:
                self.log(f"  would back up {back:.1f} m first, but not here ({why}); trying from here")
                back = 0.0
        if back > 0.1 and self.costmap.cost(*behind) >= LETHAL:
            self.log("  no room behind to back up; trying the new route from here")
            back = 0.0
        if back > 0.1 and hasattr(self.nav, "backup"):
            self.log(f"  backing up {back:.1f} m first (room to turn away from it)")
            self.stats["backups"] += 1
            self.back_up(float(back), 20)
            p2 = self.pose()
            alt = (self.plan_avoiding(p2[:2], goal_pose, blocker_at) if p2 else None) or alt
        return alt, self.points(alt)
