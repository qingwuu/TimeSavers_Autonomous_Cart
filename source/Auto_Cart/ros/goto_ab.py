#!/usr/bin/env python3
"""After exploration: record point B, and send the cart to A or B.

  A = where the last exploration started (maps/explore_points.yaml, written by the exploration UI).
      If that file has no A (the sim, or before any exploration), A from maps/places.yaml is used
      (ros/places.py save A).
  B = recorded with the UI's "Record B" button: the cart's pose at that moment. Kept as B in maps/places.yaml,
      so ros/places.py list / go B / show see it too.

Triggers:
  * either button on the cart -> go to A. Read from /cart/status (std_msgs/String JSON from cart_base.py,
    d12_pressed / d13_pressed). A press counts once the button reads pressed on 2 status lines in a row after
    it was released for RELEASE_BEFORE_PRESS s, so a bouncing or held button acts once.
    /cart_button (std_msgs/UInt8) is a stand-in for the sim and tests: any message = one press.
  * UI "Go to B" -> go to B,  UI "Record B" -> record B,  UI "Cancel" -> stop the current trip
Everything is refused while exploration runs (run/explore.state: starting / exploring, or paused),
so a button press can never fight the explorer for Nav2.

A button press while the cart is driving to B turns it around to A (the press means "come to A").
A press while it already drives to A changes nothing. The e-stop is still the way to stop it now.

How a trip is driven (GOTO_AB_MODE): "rules" (default) uses the traffic rules of ros/traffic_rules.py, the same
Driver as the sim's run_scenario.py: plan once, follow it, wait for a blocker and go on 2 s after it is clear,
re-route after 10 / 60 s, re-plan (up to 5x) when the controller fails with nothing in the way (e.g. a late
map -> odom), clear the local costmap when stuck. On the real cart (CART_REAL=1) it never reverses (no sensor sees
behind), and "needs a human" gives up after HELP_WAIT s. "plain" sends one navigate_to_pose goal instead.

Arrival heading: the cart arrives facing the way the planned path comes in (Nav2 compute_path_to_pose, last 0.5 m),
not the heading stored with A / B: in a 1.6-2 m corridor it has no room to turn in place at the end.
Stops: Cancel, the UI's STOP (/cart_disable), the watchdog hold (/cart_hold) and the e-stop (/cart/status) end the
trip for good: the goal is cancelled (also one Nav2 accepts only afterwards) and no resend follows. Nothing is sent
while the e-stop is pressed or latched or the hold is on.

Points are in the map frame of the SLAM session that recorded them. A point recorded before the running
slam_toolbox process started is refused (the stack was restarted: new map frame), and so is a B recorded before
the current A (a new exploration since).

Run the node (needs Nav2 up, as after exploration; the sim's navigate.launch.py works too):
  python3 ros/goto_ab.py run                 (real cart: CART_REAL=1; the UI starts it there by itself)
Control it (this is what the UI calls; each prints one line and exits 0 on success, 1 if refused):
  python3 ros/goto_ab.py record-b | go-a | go-b | cancel
  python3 ros/goto_ab.py status              (JSON; reads run/goto_ab.state, no ROS needed)
In the sim, a cart button press is:
  ros2 topic pub --once /cart_button std_msgs/msg/UInt8 "{data: 1}"
"""
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import yaml


def bound_nav_waits():
    """Under load a Nav2 action's goal/result answer can get lost (the server logs "Failed to send goal response
    (timeout)"), and nav2_simple_commander waits for it with no timeout: a trip hung forever at "Getting path..."
    (2026-12-07 23:00). Bound every such wait: 20 s with no answer raises, so the trip fails with a clear message
    instead of hanging, and the next Go to A / B works."""
    import rclpy
    import nav2_simple_commander.robot_navigator as rn
    if getattr(rn, "_cart_bounded", False):
        return
    orig = rclpy.spin_until_future_complete

    def bounded(node, future, executor=None, timeout_sec=None):
        orig(node, future, executor, 20.0 if timeout_sec is None else timeout_sec)
        if timeout_sec is None and not future.done():
            raise RuntimeError("Nav2 did not answer within 20 s (its answer was lost under load): try again")

    rn.rclpy.spin_until_future_complete = bounded
    rn._cart_bounded = True



def rclpyTime():
    import rclpy.time
    return rclpy.time.Time()

ROOT = Path(__file__).resolve().parent.parent
PLACES = ROOT / "maps/places.yaml"              # same file as ros/places.py
EXPLORE_POINTS = ROOT / "maps/explore_points.yaml"
EXPLORE_STATE = ROOT / "run/explore.state"
STATE = ROOT / "run/goto_ab.state"
SIM_TIME = os.environ.get("CART_REAL") != "1"
# How a trip is driven: "rules" (default) = the traffic rules of ros/traffic_rules.py (wait for blockers, re-plan,
# re-route, clear stale marks; on the real cart never reversing); "plain" = one Nav2 navigate_to_pose goal.
MODE = os.environ.get("GOTO_AB_MODE", "rules")
TRIP_TIMEOUT = 15 * 60.0  # s, a trip by the rules gives up after this
HELP_WAIT = 300.0        # s, real cart: blocked with no other route, "needs a human", then give up after this
BUSY_EXPLORING = ("starting", "exploring", "paused")
BUTTON_DEBOUNCE = 1.0   # s, presses closer together than this count once
QUICK_FAIL = 3.0        # s, a goal Nav2 refuses or aborts this fast was not really tried (busy Jetson): resend
QUICK_RETRIES = 3
MIN_CLEARANCE = 1.1     # m, map obstacle closer than this to B's centre: warn (cart corners reach 0.90 m)
CAMERA_STALE = 1.0      # s without a /camera/blocked message: the camera sends no frames = blocked
RELEASE_BEFORE_PRESS = 1.0  # s, a real button must read released this long before a new press counts


# ---------- files (no ROS here, so this part can be tested anywhere) ----------

def _read_yaml(path):
    try:
        return yaml.safe_load(path.read_text()) or {}
    except (OSError, yaml.YAMLError):
        return {}


def _write_atomic(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


def _pose(d):
    """A dict with numeric x, y, yaw -> that dict, else None."""
    try:
        return {"x": float(d["x"]), "y": float(d["y"]), "yaw": float(d.get("yaw", 0.0))}
    except (KeyError, TypeError, ValueError):
        return None


def _epoch(t):
    """A time as epoch seconds (number or ISO text), None if missing or unreadable."""
    if t is None:
        return None
    if isinstance(t, (int, float)):
        return float(t)
    if hasattr(t, "timestamp"):     # YAML turns unquoted ISO times into datetime
        return t.timestamp()
    try:
        from datetime import datetime
        return datetime.fromisoformat(str(t)).timestamp()
    except ValueError:
        return None


def point_a(points=None, places=None):
    """(pose, time, source) for A, or (None, None, why)."""
    a = _read_yaml(points or EXPLORE_POINTS).get("A")
    p = _pose(a) if isinstance(a, dict) else None
    if p:
        return p, _epoch(a.get("time")), "exploration start"
    a = _read_yaml(places or PLACES).get("A")
    p = _pose(a) if isinstance(a, dict) else None
    if p:
        return p, _epoch(a.get("time")), "places.yaml"
    return None, None, "no point A yet: start an exploration first (it records A)"


def point_b(places=None):
    b = _read_yaml(places or PLACES).get("B")
    p = _pose(b) if isinstance(b, dict) else None
    return (p, _epoch(b.get("time"))) if p else (None, None)


def save_b(pose, places=None, now=None):
    places = places or PLACES
    data = _read_yaml(places)
    data["B"] = {"x": round(pose["x"], 3), "y": round(pose["y"], 3), "yaw": round(pose["yaw"], 3),
                 "time": round(now if now is not None else time.time(), 1)}
    _write_atomic(places, yaml.safe_dump(data))
    return data["B"]


def exploration_status(path=None):
    """'idle', 'exploring', ... from run/explore.state (JSON, YAML or a bare word). Missing file -> 'idle'."""
    try:
        text = (path or EXPLORE_STATE).read_text().strip()
    except OSError:
        return "idle"
    for parse in (json.loads, yaml.safe_load):
        try:
            d = parse(text)
        except Exception:
            continue
        if isinstance(d, dict):
            if d.get("paused") is True:
                return "paused"
            for k in ("state", "status"):
                if k in d:
                    return str(d[k]).lower()
        if isinstance(d, str):
            return d.split()[0].lower() if d.split() else "idle"
    return text.split()[0].lower() if text else "idle"


def slam_started(proc="/proc"):
    """Epoch seconds when the running slam_toolbox process started (the current map's frame was born then),
    None if none runs (the sim on a saved map with AMCL) or it can't be read."""
    try:
        btime = next(float(l.split()[1]) for l in open(f"{proc}/stat") if l.startswith("btime"))
        hz = os.sysconf("SC_CLK_TCK")
    except (OSError, StopIteration, ValueError):
        return None
    starts = []
    for d in Path(proc).iterdir():
        if not d.name.isdigit():
            continue
        try:
            if b"slam_toolbox" not in (d / "cmdline").read_bytes() or b"goto_ab" in (d / "cmdline").read_bytes():
                continue
            stat = (d / "stat").read_text()
            starts.append(btime + int(stat.rsplit(")", 1)[1].split()[19]) / hz)
        except (OSError, ValueError, IndexError):
            continue
    return min(starts) if starts else None


def check_go(target, points=None, places=None, explore_state=None, slam_start=None):
    """(pose, None) if the cart may go to target 'A' or 'B' now, else (None, reason)."""
    st = exploration_status(explore_state)
    if st in BUSY_EXPLORING:
        return None, f"exploration is {st}: stop it first"
    a, a_time, a_why = point_a(points, places)
    slam = slam_start if slam_start is not None else slam_started()
    old = "was recorded before the current map was started (SLAM restarted): it points to the wrong place"
    if target == "A":
        if a and slam and a_time and a_time < slam:
            return None, f"A {old}. Reset, then Start an exploration to record a new A"
        return (a, None) if a else (None, a_why)
    b, b_time = point_b(places)
    if not b:
        return None, "no point B yet: press Record B where B should be"
    if slam and b_time and b_time < slam:
        return None, f"B {old}. Record B again"
    if a and a_time and b_time and b_time < a_time:
        return None, "B was recorded before the last exploration (old map): record B again"
    return b, None


def arrival_heading(pts, back=0.5):
    """Heading (rad) of the last `back` m of a route [(x, y), ...], None if it is shorter."""
    if len(pts) < 2:
        return None
    end = pts[-1]
    for x, y in reversed(pts[:-1]):
        if math.hypot(end[0] - x, end[1] - y) >= back:
            return math.atan2(end[1] - y, end[0] - x)
    return None


def clearance(data, width, height, res, ox, oy, x, y, radius=2.0):
    """Distance (m) from (x, y) to the nearest occupied map cell (>= 65) within radius, None if none."""
    import numpy as np
    g = np.asarray(data, dtype=np.int16).reshape(height, width)
    cx, cy, r = int((x - ox) / res), int((y - oy) / res), int(radius / res) + 1
    x0, x1, y0, y1 = max(cx - r, 0), min(cx + r + 1, width), max(cy - r, 0), min(cy + r + 1, height)
    if x0 >= x1 or y0 >= y1:
        return None
    ys, xs = np.nonzero(g[y0:y1, x0:x1] >= 65)
    if not len(xs):
        return None
    d = np.hypot(ox + (xs + x0 + 0.5) * res - x, oy + (ys + y0 + 0.5) * res - y).min()
    return float(d) if d <= radius else None


def failure_reason(target, nav_logs, moved, error_msg=""):
    """A plain sentence for a failed trip, from Nav2's own words (warnings/errors logged during the trip)."""
    text = " ".join(nav_logs).lower()
    parts = [f"could not reach {target}"]
    if "collision ahead" in text:
        parts.append("the controller saw a collision ahead on the path")
    elif "no valid path" in text or "failed to create plan" in text or "planning algorithm" in text:
        parts.append("Nav2 found no path")
    elif "patience exceeded" in text or "progress" in text:
        parts.append("the cart made no progress")
    elif error_msg:
        parts.append(error_msg)
    elif nav_logs:
        parts.append(nav_logs[-1][:120])
    if moved is not None and moved < 0.05:
        parts.append("The cart did not move: probably no room to pull away here (a wall close to a corner). "
                     "Move it about 1 m into open space and try again")
    return ": ".join(parts[:2]) + (". " + ". ".join(parts[2:]) if len(parts) > 2 else "")


class RealCartMoves:
    """Real-cart hooks for traffic_rules.Driver, from ros/explore.py's rules (the cart's corners sweep ~0.9 m when it
    turns on the spot; nothing sees behind it):
      * camera-seen floor: while a trip drives, the front camera's view is added to the set explore.py keeps
        (run/explore_seen.npz, same SLAM session), and the cart may back up only over cells in that set
      * turn room: a route that starts more than 45 deg off the heading, with no room to turn here, is taken by
        first driving ahead to a spot with room (explore.turn_spot_ahead), else by backing straight out to one over
        camera-seen floor, else NeedsHuman."""

    def __init__(self, drv, log):
        import explore as ex
        import numpy
        from geometry_msgs.msg import PoseStamped
        from traffic_rules import NeedsHuman
        self.ex, self.drv, self.log = ex, drv, log
        self.np, self.PoseStamped, self.NeedsHuman = numpy, PoseStamped, NeedsHuman
        ex.SLAM_SESSION = ex.slam_session()
        self.seen = ex.load_seen(ex.SEEN_FILE)
        self.view, self._cm = None, (None, None)
        self.moves = 0
        self.camera_blocked = lambda: False   # set by the node: /camera/blocked non-empty
        # for the straight move: local costmap layers (odom frame) and the cart's motion commands
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.Twist, self.layers = Twist, {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        for topic, name in (("local_costmap/obstacle_layer", "lidar"), ("local_costmap/camera_layer", "camera")):
            drv.nav.create_subscription(OccupancyGrid, topic, lambda m, name=name: self.layers.__setitem__(name, m), qos)
        self.cmd_pub = drv.nav.create_publisher(Twist, "cmd_vel", 1)

    def cm(self):
        m = self.drv.map_msg
        if m is None:
            return None
        if self._cm[0] is not m:
            self._cm = (m, self.ex.clearance_map(m))
        return self._cm[1]

    def note_view(self, pose):
        """Add what the camera sees now (every 0.1 m or 0.2 rad)."""
        cm, v = self.cm(), self.view
        if cm is None or pose is None or self.camera_blocked():
            return   # a covered or silent camera sees nothing: no floor counts as seen
        x, y, yaw = pose
        if v is None or math.hypot(x - v[0], y - v[1]) >= 0.1 or self.ex.angle_off(yaw, v[2]) >= 0.2:
            self.view = pose
            self.seen.update(self.ex.camera_view(cm, x, y, yaw))   # in memory only: the file is explore.py's

    def reverse_ok(self, dist):
        p, cm = self.drv.pose(), self.cm()
        if p is None or cm is None:
            return False, "no pose or map to check the way back"
        x, y, yaw = p
        route = [(x - d * math.cos(yaw), y - d * math.sin(yaw)) for d in self.np.arange(0.0, dist + 1e-6, 0.1)]
        if any(self.ex.clear_at(cm, px, py) < self.ex.PASS_HALF for px, py in route[1:]):
            return False, "too narrow behind on the map"
        unseen = self.ex.unseen_cells(self.seen, route, yaw)
        if unseen:
            return False, f"{unseen} cells behind were never seen by the camera this run"
        return True, ""

    def wait_task(self):
        while not self.drv.nav.isTaskComplete():
            self.drv.spin(0.1)

    def prepare_path(self, path):
        ex, drv = self.ex, self.drv
        p, cm = drv.pose(), self.cm()
        if p is None or cm is None or len(path.poses) < 2:
            return False
        x, y, yaw = p
        pts = drv.points(path)
        kind, val = ex.turn_decision(cm, pts, x, y, yaw, ex.clear_at(cm, x, y), turned=self.moves > 0)
        if kind not in ("turn spot", "no turn"):
            return False          # cut / alley / travel heading are about exploring a goal, not about A and B
        self.moves += 1
        if self.moves > 3:
            raise self.NeedsHuman("keeps needing room to turn: needs a human")
        if kind == "turn spot":
            sx, sy, syaw = val
            self.log(f"the route starts behind the cart and there is no room to turn here: driving ahead to "
                     f"({sx:.1f}, {sy:.1f}) where there is")
            g = self.PoseStamped()
            g.header.frame_id = "map"
            g.header.stamp = drv.nav.get_clock().now().to_msg()
            g.pose.position.x, g.pose.position.y = sx, sy
            g.pose.orientation.z, g.pose.orientation.w = math.sin(syaw / 2), math.cos(syaw / 2)
            drv.nav.goToPose(g, behavior_tree=ex.BT_XML)
            self.wait_task()
            return True
        plan = ex.straight_back_plan(cm, x, y, yaw)
        if plan is None:
            raise self.NeedsHuman("no room to turn here, none ahead, and none within 3 m straight back: needs a human")
        route, dist = plan
        ok, why = self.reverse_ok(dist)
        if not ok:
            raise self.NeedsHuman(f"no room to turn here and none ahead; not backing out ({why}): needs a human")
        if drv.costmap.grid is not None and any(drv.costmap.cost(px, py) >= 99 for px, py in route[1:]):
            raise self.NeedsHuman("no room to turn here and the costmap has something behind: needs a human")
        self.log(f"no room to turn here and none ahead: backing out slowly {dist:.1f} m to a spot with room")
        self.straight_move(-1, float(dist))
        return True

    def odom_pose(self):
        t = self.drv.nav.tf_buffer.lookup_transform("odom", "base_link", rclpyTime()).transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def lane_room(self, sign):
        """Free distance (m) past the front (sign +1) or back edge in the cart's lane, from the latest /scan."""
        m = self.drv.sources.get("lidar")
        if m is None:
            return 9.0
        np = self.np
        r = np.asarray(m.ranges)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        f = np.isfinite(r)
        x, y = r[f] * np.cos(a[f]), r[f] * np.sin(a[f])
        lane = np.abs(y) < 0.47
        d = (x[lane & (x > 0.8)] - 0.8) if sign > 0 else (-0.8 - x[lane & (x < -0.8)])
        return float(d.min()) if len(d) else 9.0

    def straight_move(self, sign, dist):
        """explore.py's straight move (e452cb9): straight forward (+1) or back (-1) up to dist m at REVERSE_SPEED on
        /cmd_vel (through speed_zones and the collision monitor). Stops when the lidar or the local costmap shows
        something within ESCAPE_GAP in the lane, after 5 s without progress, or when the trip ends (Driver.spin
        raises TripStopped on Cancel / STOP / hold / e-stop). Always ends with zero commands. Returns m moved."""
        ex, drv = self.ex, self.drv
        cmd = self.Twist()
        p0 = drv.pose()
        if p0 is None:
            return 0.0
        speed = ex.REVERSE_SPEED
        end = time.monotonic() + dist / speed * 3 + 5
        last_p, last_t, moved = p0[:2], time.monotonic(), 0.0
        try:
            while time.monotonic() < end:
                drv.spin(0.1)
                p = drv.pose()
                if p is None:
                    break
                self.note_view(p)
                moved = math.hypot(p[0] - p0[0], p[1] - p0[1])
                if moved >= dist:
                    break
                if self.lane_room(sign) < ex.ESCAPE_GAP:
                    self.log(f"straight move: something within {ex.ESCAPE_GAP:.2f} m {'ahead' if sign > 0 else 'behind'}, stopping")
                    break
                try:
                    ox, oy, oyaw = self.odom_pose()
                    if ex.lane_lethal(self.layers, ox, oy, oyaw, sign, ex.ESCAPE_GAP) is not None:
                        self.log("straight move: the costmap has an obstacle right in the way, stopping")
                        break
                except Exception:   # tf2: cannot check, so do not move
                    break
                if math.hypot(p[0] - last_p[0], p[1] - last_p[1]) > 0.02:
                    last_p, last_t = p[:2], time.monotonic()
                elif time.monotonic() - last_t > 5.0:
                    self.log("straight move: no progress for 5 s (held by the safety checks?), stopping")
                    break
                cmd.linear.x, cmd.angular.z = sign * speed, 0.0
                self.cmd_pub.publish(cmd)
        finally:
            cmd.linear.x = cmd.angular.z = 0.0
            for _ in range(3):
                self.cmd_pub.publish(cmd)
                time.sleep(0.05)
        return moved


# ---------- the ROS node ----------

def run_node():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from nav_msgs.msg import OccupancyGrid
    from rcl_interfaces.msg import Log
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, Empty, String, UInt8
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformListener

    class GotoAB(Node):
        def __init__(self):
            super().__init__("goto_ab", parameter_overrides=[
                Parameter("use_sim_time", value=SIM_TIME)])
            self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
            # Idle cost matters on the busy Jetson: no permanent TF, /map or /rosout subscriptions. Record B listens to
            # TF and /map for a moment; a trip watches /rosout while it runs; the cart's position comes from Nav2's feedback.
            self.last_xy = None
            self.slow = ReentrantCallbackGroup()   # Record B waits for TF on its own thread
            self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
            self.goal = None          # current navigate_to_pose goal handle
            self.plan_goal = None     # current compute_path_to_pose goal handle
            self.lock = threading.RLock()
            self.worker = None
            # Stopping must work from here, whatever the trip thread is doing (it may be inside a blocking Nav2
            # call): cancel ALL goals of every Nav2 action a trip can start, and send zero speed.
            self.cancel_clis = [self.create_client(CancelGoal, f"/{a}/_action/cancel_goal") for a in
                                ("follow_path", "navigate_to_pose", "compute_path_to_pose", "drive_on_heading",
                                 "backup", "spin")]
            self.zero_pub = self.create_publisher(Twist, "cmd_vel", 1)
            # the safety chain holding all motion (speed_zones, e.g. the camera covered): a trip waits, it is not stuck
            # /speed_zones/stop_reason: sent only on change, latched ("" = no stop; camera holds contain "camera").
            # /camera/blocked: sent with every camera frame ("" = clear); silent = no frames = blocked.
            self.stop_reason, self.cam_text, self.cam_time = "", "", None
            self.create_subscription(String, "/speed_zones/stop_reason", lambda m: setattr(self, "stop_reason", m.data),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(String, "/camera/blocked", self.on_camera_blocked, 10)
            self.trip = 0             # bumped whenever a trip starts or ends: late callbacks of old trips do nothing
            self.retry_timer = None
            self.tries, self.sent_at = 0, 0.0
            self.target = None        # 'A' / 'B' while driving
            self.cart, self.hold = None, False   # last /cart/status, watchdog hold
            self.create_subscription(Empty, "cart_disable", self.on_disable, 10)
            self.nav_logs, self.start_xy = [], None   # Nav2 warnings/errors during the trip, cart position at start
            self.log_sub = None
            self.create_subscription(Bool, "cart_hold", self.on_hold,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.last_press = 0.0
            self.state = {"state": "idle", "target": None, "message": "ready", "remaining_m": None}
            self.status_pub = self.create_publisher(String, "goto_ab/status", 10)
            self.create_subscription(UInt8, "cart_button", lambda m: self.on_button(f"sim button {m.data}"), 10)
            self.create_subscription(String, "cart/status", self.on_cart_status, 10)
            self.released_since = None   # monotonic time both real buttons last read released (None: not yet)
            self.held = 0                # status lines in a row with a button pressed
            self.create_service(Trigger, "goto_ab/record_b", self.srv_record_b, callback_group=self.slow)
            for name, fn in (("go_a", lambda q, r: self.srv_go("A", r)),
                             ("go_b", lambda q, r: self.srv_go("B", r)), ("cancel", self.srv_cancel)):
                self.create_service(Trigger, f"goto_ab/{name}", fn)
            self.create_timer(1.0, self.publish_state)
            self.publish_state()
            self.get_logger().info("goto_ab ready: cart buttons -> A, services goto_ab/record_b, go_a, go_b, cancel")

        def set_state(self, state, message, target=None, remaining=None):
            self.state = {"state": state, "target": target, "message": message, "remaining_m": remaining}
            self.get_logger().info(f"{state}: {message}")
            self.publish_state()

        def publish_state(self):
            s = dict(self.state, time=round(time.time(), 1))
            a, _, a_src = point_a()
            b, _ = point_b()
            s.update(A=a, A_source=a_src if a else None, B=b, exploration=exploration_status())
            text = json.dumps(s)
            self.status_pub.publish(String(data=text))
            try:
                _write_atomic(STATE, text)
            except OSError as e:
                self.get_logger().warn(f"could not write {STATE}: {e}")

        # --- inputs ---
        def on_camera_blocked(self, msg):
            self.cam_text, self.cam_time = msg.data, time.monotonic()

        def camera_hold(self):
            """Why the camera holds all motion now ("" = it doesn't): speed_zones' camera stop, a blocked lens,
            or no camera frames for 1 s (real cart only: the sim has no /camera/blocked)."""
            if "camera" in self.stop_reason:
                return self.stop_reason
            if SIM_TIME:
                return ""
            if self.cam_time is None or time.monotonic() - self.cam_time > CAMERA_STALE:
                return "no camera frames"
            return f"camera blocked: {self.cam_text}" if self.cam_text else ""

        def on_cart_status(self, msg):
            try:
                s = json.loads(msg.data)
            except ValueError:
                return
            self.cart = s
            if self.target and (s.get("estop_active") or s.get("drive_state") in (2, 3)):
                self.abort_trip("stopped", f"trip to {self.target} stopped (e-stop)")
            now = time.monotonic()
            if not (s.get("d12_pressed") or s.get("d13_pressed")):
                self.held = 0
                if self.released_since is None:
                    self.released_since = now
                return
            self.held += 1
            if self.held == 2 and self.released_since is not None and now - self.released_since >= RELEASE_BEFORE_PRESS:
                self.on_button("D12" if s.get("d12_pressed") else "D13")
            if self.held >= 2:
                self.released_since = None    # must be released again (for RELEASE_BEFORE_PRESS) before the next press

        def on_button(self, which):
            now = time.monotonic()
            if now - self.last_press < BUTTON_DEBOUNCE:
                return
            self.last_press = now
            self.get_logger().info(f"cart button {which} pressed")
            if self.target == "A":
                return                              # already on the way to A
            ok, why = self.go("A")
            if not ok:
                self.set_state("refused", f"button: {why}")

        def srv_record_b(self, req, res):
            if self.target:
                res.success, res.message = False, f"the cart is driving to {self.target}: wait or cancel first"
                return res
            buf, grid = Buffer(), []
            listener = TransformListener(buf, self)
            sub = self.create_subscription(OccupancyGrid, "map", grid.append,
                                           QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                           callback_group=self.slow)
            try:
                end = time.monotonic() + 3.0
                while time.monotonic() < end and not (buf.can_transform("map", "base_link", rclpy.time.Time())
                                                      and grid):
                    time.sleep(0.05)
                t = buf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
            except Exception as e:
                res.success, res.message = False, f"cart pose unknown (no map -> base_link): {e}"
                return res
            finally:
                listener.unregister()
                self.destroy_subscription(sub)
            self.last_xy = (t.translation.x, t.translation.y)
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            b = save_b({"x": t.translation.x, "y": t.translation.y, "yaw": yaw})
            res.success, res.message = True, f"B recorded at x {b['x']:.2f}, y {b['y']:.2f}, yaw {math.degrees(b['yaw']):.0f} deg"
            m = grid[-1] if grid else None
            if m is not None:
                c = clearance(m.data, m.info.width, m.info.height, m.info.resolution, m.info.origin.position.x,
                              m.info.origin.position.y, b["x"], b["y"])
                if c is not None and c < MIN_CLEARANCE:
                    res.message += (f". Warning: a wall is {c:.2f} m from the cart's centre (corners reach 0.90 m): "
                                    "B may be too tight to drive away from. Better record it about 1 m into open space")
            self.set_state("idle", res.message)
            return res

        def on_log(self, msg):
            if self.target and msg.level >= 30 and msg.name in (
                    "controller_server", "planner_server", "bt_navigator", "behavior_server", "collision_monitor"):
                self.nav_logs = (self.nav_logs + [msg.msg])[-20:]

        def watch_logs(self, on):
            if on and not self.log_sub:
                self.log_sub = self.create_subscription(Log, "/rosout", self.on_log, 50)
            elif not on and self.log_sub:
                self.destroy_subscription(self.log_sub)
                self.log_sub = None

        def srv_go(self, target, res):
            res.success, res.message = self.go(target)
            if not res.success:
                self.set_state("refused", res.message)
            return res

        def srv_cancel(self, req, res):
            t = self.target
            self.abort_trip("idle", f"trip to {t} cancelled" if t else "nothing to cancel")
            res.success, res.message = True, f"trip to {t} cancelled" if t else "nothing to cancel"
            return res

        # --- stops from elsewhere: the UI's STOP (/cart_disable), the watchdog hold, the e-stop ---
        def on_disable(self, _):
            if self.target:
                self.abort_trip("stopped", f"trip to {self.target} stopped (STOP pressed)")

        def on_hold(self, msg):
            self.hold = msg.data
            if msg.data and self.target:
                self.abort_trip("stopped", f"trip to {self.target} stopped (watchdog hold)")

        def blocked(self):
            """Why the cart must not be sent anywhere now (None: ok)."""
            if self.hold:
                return "the watchdog holds the motors (/cart_hold)"
            st = self.cart
            if st is not None and (st.get("estop_active") or st.get("drive_state") in (2, 3)):
                return "the e-stop is pressed or latched: release it and re-enable first"
            return None

        def abort_trip(self, state, message):
            """End the trip for good: cancel the goal we hold, make any goal still on its way cancel itself when it
            is accepted (new trip id), drop a pending resend, and ask Nav2 to cancel navigate_to_pose goals."""
            with self.lock:
                self._abort_trip(state, message)

        def _abort_trip(self, state, message):
            t = self.target
            self.trip += 1
            self.target = None
            self.watch_logs(False)
            if self.retry_timer:
                self.retry_timer.cancel()
                self.retry_timer = None
            for h in (self.goal, self.plan_goal):
                if h:
                    h.cancel_goal_async()
            self.goal = self.plan_goal = None
            if t:
                self.stop_all_nav()
            self.set_state(state, message, t)

        def stop_all_nav(self):
            """Cancel every goal of the Nav2 actions a trip uses (an empty CancelGoal request = all goals) and send
            zero speed. Non-blocking: safe from any callback."""
            for cli in self.cancel_clis:
                if cli.service_is_ready():
                    cli.call_async(CancelGoal.Request())
                else:
                    self.get_logger().warn(f"stop: {cli.srv_name} not available, could not cancel there")
            z = Twist()
            for _ in range(3):
                self.zero_pub.publish(z)

        # --- driving ---
        def go(self, target, retry=False):
            pose, why = check_go(target)
            if not pose:
                return False, why
            why = self.blocked()
            if why:
                return False, why
            if self.camera_hold() == "no camera frames":
                return False, "not driving: no camera frames (camera or camera_persist off)"
            if not self.nav.server_is_ready():
                return False, "Nav2 is not running (no navigate_to_pose)"
            if self.target and not retry:
                self.abort_trip("idle", f"trip to {self.target} replaced by a trip to {target}")
            if not retry:
                self.tries = 0
                self.nav_logs, self.start_xy = [], None
                self.watch_logs(True)
            self.trip += 1
            trip = self.trip
            self.target = target
            self.set_state("driving", f"going to {target}" + (f" (try {self.tries + 1})" if retry else ""), target)
            if MODE == "rules":
                prev = self.worker
                self.worker = threading.Thread(target=self.run_rules, args=(trip, target, pose, prev), daemon=True)
                self.worker.start()
                return True, f"going to {target}"
            # Arrival heading: the direction the planned path arrives in, not the stored one. In a 1.6-2 m corridor
            # the cart has no room to turn in place, so it must arrive the way it is driving.
            if self.planner.server_is_ready():
                g = ComputePathToPose.Goal()
                g.goal = self.pose_msg(pose["x"], pose["y"], pose["yaw"])
                g.use_start = False
                self.plan_goal = None
                f = self.planner.send_goal_async(g)
                f.add_done_callback(lambda f: self.on_plan_accepted(trip, target, pose, f))
            else:
                self.send_nav(trip, target, pose, self.bearing(pose))
            return True, f"going to {target}"

        def run_rules(self, trip, target, pose, prev=None):
            """One trip driven by the traffic rules, in its own thread with its own Nav2 client node (made per trip,
            so the idle node stays light). Anything that ends the trip bumps self.trip: Driver.spin() then raises."""
            from nav2_simple_commander.robot_navigator import BasicNavigator
            from traffic_rules import Driver, NeedsHuman, TripStopped
            nav, result, last = None, None, []
            # one trip thread at a time (they share rclpy's global executor, and an old one must never send a goal
            # after this trip started): wait for it to end, however long; give up if this trip ends meanwhile
            while prev is not None and prev.is_alive():
                prev.join(0.5)
                if trip != self.trip:
                    return

            def log(text):
                last.append(text)
                del last[:-5]
                self.get_logger().info(f"[rules] {text}")
                if trip == self.trip:
                    self.state.update(message=text[:200])

            try:
                bound_nav_waits()
                nav = BasicNavigator(f"goto_ab_driver_{trip}")
                nav.set_parameters([Parameter("use_sim_time", value=SIM_TIME)])
                nav.tf_buffer = Buffer()
                nav.tf_listener = TransformListener(nav.tf_buffer, nav)
                stopped = lambda: trip != self.trip   # noqa: E731

                def guarded(fn):
                    """No Nav2 request once the trip has ended; one that raced with the end is cancelled at once."""
                    def call(*a, **k):
                        if stopped():
                            raise TripStopped()
                        r = fn(*a, **k)
                        if stopped():
                            try:
                                nav.cancelTask()
                            except Exception:
                                pass
                            raise TripStopped()
                        return r
                    return call
                for name in ("followPath", "goToPose", "getPath", "backup", "driveOnHeading", "spin",
                             "clearLocalCostmap", "clearGlobalCostmap"):
                    if hasattr(nav, name):
                        setattr(nav, name, guarded(getattr(nav, name)))
                drv = Driver(nav, log)
                drv.should_stop = stopped
                drv.held = self.camera_hold   # only the camera's hold: a lidar front stop is a blocker (wait, re-route)
                real = None
                if not SIM_TIME:
                    import explore
                    real = RealCartMoves(drv, log)
                    drv.reverse_ok, drv.prepare_path = real.reverse_ok, real.prepare_path
                    drv.backup_speed = explore.REVERSE_SPEED
                    drv.backup_fn = lambda d: real.straight_move(-1, d)
                    drv.give_up_after_help = HELP_WAIT
                    drv.clear_costmap_ok = False   # it would erase remembered table tops (the real BT never clears)
                    real.camera_blocked = lambda: bool(self.camera_hold())

                def tick():
                    p = drv.pose()
                    if real is not None:
                        real.note_view(p)
                    if p:
                        self.last_xy = p[:2]
                        if self.start_xy is None:
                            self.start_xy = p[:2]
                drv.tick = tick
                # arrival heading from a first plan (see the module docstring), else straight from the cart
                goal = self.pose_msg(pose["x"], pose["y"], pose["yaw"])
                path = nav.getPath(goal, goal, use_start=False)
                yaw = arrival_heading([(q.pose.position.x, q.pose.position.y) for q in path.poses]) if path else None
                goal = self.pose_msg(pose["x"], pose["y"], self.bearing(pose) if yaw is None else yaw)
                result = drv.drive(target, goal, TRIP_TIMEOUT)
            except TripStopped:
                result = "stopped"
            except NeedsHuman as e:
                result = "needs a human"
                last.append(str(e))
            except Exception as e:
                result = f"error: {type(e).__name__}: {e}"
                self.get_logger().error(f"[rules] {result}")
            finally:
                if nav is not None:
                    try:
                        nav.cancelTask()
                    except Exception:
                        pass
                    try:
                        nav.tf_listener.unregister()
                    except Exception:
                        pass
                    nav.destroy_node()
            with self.lock:
                if trip != self.trip:            # ended from outside: abort_trip already said why
                    return
                self.trip += 1
                self.target = None
                self.watch_logs(False)
                if result == "reached":
                    self.set_state("arrived", f"arrived at {target}", target)
                    return
                now, start = self.last_xy, self.start_xy
                moved = math.hypot(now[0] - start[0], now[1] - start[1]) if now and start else None
                why = failure_reason(target, self.nav_logs, moved, last[-1] if last else "")
                if result != "failed":
                    why += f" ({result})"
                self.set_state("failed", why, target)

        def pose_msg(self, x, y, yaw):
            m = PoseStamped()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.pose.position.x, m.pose.position.y = x, y
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            return m

        def bearing(self, pose):
            """Fallback arrival heading: straight from the cart to the place."""
            if self.last_xy:
                return math.atan2(pose["y"] - self.last_xy[1], pose["x"] - self.last_xy[0])
            return pose["yaw"]

        def on_plan_accepted(self, trip, target, pose, fut):
            h = fut.result()
            if not h.accepted:
                if trip == self.trip:
                    self.send_nav(trip, target, pose, self.bearing(pose))
                return
            if trip != self.trip:
                h.cancel_goal_async()
                return
            self.plan_goal = h
            h.get_result_async().add_done_callback(lambda f: self.on_plan(trip, target, pose, f))

        def on_plan(self, trip, target, pose, fut):
            if trip != self.trip:
                return
            self.plan_goal = None
            yaw = None
            try:
                yaw = arrival_heading([(p.pose.position.x, p.pose.position.y) for p in fut.result().result.path.poses])
            except Exception:
                pass
            if yaw is None:
                yaw = self.bearing(pose)
            self.send_nav(trip, target, pose, yaw)

        def send_nav(self, trip, target, pose, yaw):
            if trip != self.trip:
                return
            why = self.blocked()
            if why:
                self.abort_trip("refused", why)
                return
            g = NavigateToPose.Goal()
            g.pose = self.pose_msg(pose["x"], pose["y"], yaw)
            if not SIM_TIME:
                import explore
                g.behavior_tree = explore.BT_XML   # the real tree: no BackUp / Spin, retries a late map -> odom
            self.goal = None
            self.sent_at = time.monotonic()
            self.get_logger().info(f"goal {target}: ({pose['x']:.2f}, {pose['y']:.2f}), arrival heading "
                                   f"{math.degrees(yaw):.0f} deg (stored {math.degrees(pose['yaw']):.0f})")
            f = self.nav.send_goal_async(g, feedback_callback=lambda fb: self.on_feedback(trip, target, fb))
            f.add_done_callback(lambda f: self.on_accepted(trip, target, f))

        def on_feedback(self, trip, target, fb):
            if trip == self.trip:
                p = fb.feedback.current_pose.pose.position
                self.last_xy = (p.x, p.y)
                if self.start_xy is None:
                    self.start_xy = self.last_xy
                d = round(fb.feedback.distance_remaining, 2)
                self.state.update(remaining_m=d, message=f"going to {target}, {d:.1f} m left")

        def on_accepted(self, trip, target, fut):
            handle = fut.result()
            if trip != self.trip:                   # cancelled or replaced while Nav2 was accepting it
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                if not self.retry_soon(trip, target):
                    self.abort_trip("failed", f"Nav2 refused the goal to {target}")
                return
            self.goal = handle
            handle.get_result_async().add_done_callback(lambda f: self.on_result(trip, target, f))

        def on_result(self, trip, target, fut):
            if trip != self.trip:
                return
            from action_msgs.msg import GoalStatus
            status = fut.result().status
            self.goal = None
            if status == GoalStatus.STATUS_ABORTED and time.monotonic() - self.sent_at < QUICK_FAIL \
                    and self.retry_soon(trip, target):
                return
            self.trip += 1
            self.target = None
            self.watch_logs(False)
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.set_state("arrived", f"arrived at {target}", target)
            elif status == GoalStatus.STATUS_CANCELED:
                self.set_state("idle", f"trip to {target} cancelled", target)
            else:
                now, start = self.last_xy, self.start_xy
                moved = math.hypot(now[0] - start[0], now[1] - start[1]) if now and start else None
                err = getattr(fut.result().result, "error_msg", "") or ""
                self.set_state("failed", failure_reason(target, self.nav_logs, moved, err), target)

        def retry_soon(self, trip, target):
            """Resend the goal in 1 s if it failed at once (Nav2 busy). False when out of retries.
            Anything that ends the trip (Cancel, STOP, hold, e-stop) bumps the trip id and drops the timer."""
            if self.tries >= QUICK_RETRIES:
                return False
            self.tries += 1
            self.get_logger().warn(f"Nav2 dropped the goal to {target} at once: retry {self.tries} in 1 s")

            def again():
                if self.retry_timer:
                    self.retry_timer.cancel()
                    self.retry_timer = None
                if trip == self.trip and self.target == target and self.goal is None:
                    ok, why = self.go(target, retry=True)
                    if not ok:
                        self.abort_trip("failed", why)
            self.retry_timer = self.create_timer(1.0, again)
            return True

    rclpy.init()
    node = GotoAB()
    try:
        ex = MultiThreadedExecutor(num_threads=2)
        ex.add_node(node)
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node.target:
            node.abort_trip("stopped", "goto_ab node stopped")
        node.set_state("stopped", "goto_ab node stopped")
        node.destroy_node()
        rclpy.try_shutdown()


# ---------- used by the UI (ui/app.py), in its own process ----------

PIDFILE = ROOT / "run/goto_ab.pid"
STALE_S = 5.0    # the node rewrites STATE every second; older than this = not running


def node_pid():
    try:
        pid = int(PIDFILE.read_text())
        if "goto_ab.py run" in Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode():
            return pid
    except (OSError, ValueError):
        pass
    return None


def ensure_node():
    """Start the node (real cart) if it isn't running. Detached like explore_ctl's processes. Returns True if started."""
    if node_pid():
        return False
    import subprocess
    logs = Path.home() / "jetson-test-logs"
    logs.mkdir(exist_ok=True)
    PIDFILE.parent.mkdir(parents=True, exist_ok=True)
    with open(logs / f"goto_ab_{time.strftime('%Y%m%d_%H%M')}.log", "ab") as f:
        p = subprocess.Popen(["bash", "-c", f"source /opt/ros/jazzy/setup.bash && cd {ROOT} && exec python3 ros/goto_ab.py run"],
                             stdin=subprocess.DEVNULL, stdout=f, stderr=subprocess.STDOUT, start_new_session=True,
                             env=dict(os.environ, CART_REAL="1"))
    PIDFILE.write_text(str(p.pid))
    return True


def ui_status():
    """The node's state (JSON from STATE) plus A / B from the files, for the UI's A-to-B card."""
    try:
        s = json.loads(STATE.read_text())
    except (OSError, ValueError):
        s = {}
    if not node_pid() or time.time() - s.get("time", 0) > STALE_S:
        s = {"state": "not running", "message": "starting the A/B node…" if node_pid() else "A/B node not running"}
    a, _, a_src = point_a()
    b, _ = point_b()
    s.update(A=a, A_source=a_src if a else None, B=b, exploration=exploration_status(),
             can_go_a=check_go("A")[1], can_go_b=check_go("B")[1])   # None = allowed, else why not
    return s


def ui_command(cmd, ros):
    """cmd: record_b / go_a / go_b / cancel. ros: an explore_ctl.Ros (own rclpy context). Returns (ok, message)."""
    from std_srvs.srv import Trigger
    if cmd not in ("record_b", "go_a", "go_b", "cancel"):
        return False, f"unknown command {cmd}"
    started = ensure_node()
    r = ros.call(Trigger, f"/goto_ab/{cmd}", Trigger.Request(), 15.0 if started else 10.0)   # busy Jetson
    if r is None:
        return False, "The A/B node did not answer (see ~/jetson-test-logs/goto_ab_*.log)."
    return r.success, r.message


def call(service):
    import rclpy
    from std_srvs.srv import Trigger
    rclpy.init()
    node = rclpy.create_node("goto_ab_ctl")
    cli = node.create_client(Trigger, f"goto_ab/{service}")
    try:
        if not cli.wait_for_service(timeout_sec=3.0):
            print("goto_ab node is not running (python3 ros/goto_ab.py run)")
            return 1
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        if not fut.done():
            print("no answer from goto_ab")
            return 1
        print(fut.result().message)
        return 0 if fut.result().success else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    cmds = {"record-b": "record_b", "go-a": "go_a", "go-b": "go_b", "cancel": "cancel"}
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "run":
        run_node()
    elif cmd == "status":
        try:
            print(STATE.read_text())
        except OSError:
            print(json.dumps({"state": "not running", "message": "goto_ab node is not running"}))
    elif cmd in cmds:
        sys.exit(call(cmds[cmd]))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
