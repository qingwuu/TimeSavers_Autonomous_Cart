"""Mock backend: a simulated cart, so the UI can be developed on a laptop.

The Flask app only calls the public methods below. On the Jetson, a ROS backend with the
same methods replaces this class:

    get_map()      <- /map (nav_msgs/OccupancyGrid)
    get_state()    <- TF map->base_link, /odom, parking-node feedback
    propose()      -> ProposeParking service of the parking node
    confirm()      -> ParkAt action (Nav2 NavigateToPose underneath)
    cancel()/stop()-> cancel the action / zero velocity

The driving here is a crude stand-in for Nav2 (pure pursuit + turn in place). What matters for
the UI is the sequence of states and the decision logic, not the controller.
"""
import itertools
import math
import random
import threading
import time
from collections import deque

import geometry as geo

ACTIVE = {"NAVIGATING", "WAITING_OBSTACLE", "SETTLING"}

XY_TOL = 0.06          # position reached -> latch it and only fix heading (like Nav2 stateful goal checker)
PASS_TOL = 0.25        # drove past the goal by less than this -> accept instead of backing up
YAW_TOL = 0.05         # rad
SETTLE_HOLD = 1.0      # s still and inside tolerance before declaring PARKED
ACCEPT_XY, ACCEPT_YAW = 0.15, 0.10
WAIT_OBSTACLE = 8.0    # s to wait for something sitting in the parking spot
CHECK_DIST = 2.5       # start watching the parking spot when this close
V_MAX, V_MIN = 0.5, 0.12          # V_MIN / W_MIN stand in for the motor deadband
W_MAX, W_MIN = 0.6, 0.15
LOOKAHEAD = 0.6
POSE_NOISE = 0.008     # m, simulated localization jitter
TICK = 0.05

STATE_LABELS = {
    "IDLE": "Idle", "PROPOSED": "Awaiting confirmation", "NAVIGATING": "Driving",
    "WAITING_OBSTACLE": "Waiting", "SETTLING": "Settling", "PARKED": "Parked",
    "ACCEPTED_WITH_ERROR": "Parked (offset)", "BLOCKED": "Blocked", "CANCELED": "Canceled",
    "STOPPED": "Stopped", "FAILED": "Failed",
}


class BusyError(Exception):
    pass


def _find_start(world, x, y):
    """Nearest pose to (x, y) where the cart fits comfortably."""
    for r in [i * 0.1 for i in range(0, 40)]:
        n = 1 if r == 0 else int(2 * math.pi * r / 0.1)
        for k in range(n):
            px, py = x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)
            for yaw in [i * math.pi / 8 for i in range(16)]:
                if world.pose_cost(px, py, yaw) <= 10 and world.rotation_clear(px, py):
                    return px, py, geo.wrap(yaw)
    return x, y, 0.0


class MockBackend:
    def __init__(self, display_grid, plan_grid, start=(0.0, 0.0)):
        self.display_grid = display_grid
        self.world = geo.World(plan_grid)
        sx, sy, syaw = _find_start(self.world, *start)
        self.lock = threading.RLock()
        self.robot = {"x": sx, "y": sy, "yaw": syaw, "v": 0.0, "w": 0.0}
        self.est = dict(self.robot)
        self.state, self.phase, self.message = "IDLE", "", "Ready. Tap the map to choose a destination."
        self.proposal = self.goal = self.result = None
        self.path, self.seg, self.remaining, self.total = [], 0, 0.0, 0.0
        self.wait_until = self.settle_since = None
        self.settle_samples = []
        self.xy_latched = False
        self.last_check = 0.0
        self.log = deque(maxlen=50)
        self.log_seq = 0
        self.ids = itertools.count(1)
        self._log("info", f"Cart ready at ({sx:.2f}, {sy:.2f}).")
        threading.Thread(target=self._loop, daemon=True).start()

    # ---- public API (same shape as the future ROS backend) -------------------
    def get_map(self):
        return self.display_grid.to_msg()

    def get_config(self):
        return geo.robot_config()

    def get_state(self):
        with self.lock:
            now = time.monotonic()
            return {
                "state": self.state, "label": STATE_LABELS[self.state], "phase": self.phase,
                "message": self.message, "active": self.state in ACTIVE,
                "robot": {k: round(v, 4) for k, v in self.est.items()},
                "goal": self.goal, "proposal": self._public_proposal(),
                "path": self.path if self.state in ACTIVE else (self.proposal or {}).get("path", []),
                "remaining": round(self.remaining, 2), "total": round(self.total, 2),
                "wait_left": round(max(0.0, self.wait_until - now), 1) if self.wait_until else None,
                "result": self.result, "boxes": self.world.boxes,
                "log": list(self.log), "log_seq": self.log_seq,
            }

    def propose(self, x, y, yaw=None):
        with self.lock:
            if self.state in ACTIVE:
                raise BusyError("The cart is moving. Cancel or stop it first.")
            robot = dict(self.robot)
        p = geo.propose_parking(self.world, robot, x, y, yaw)   # slow part, outside the lock
        with self.lock:
            if self.state in ACTIVE:
                raise BusyError("The cart started moving while the spot was being checked.")
            p["id"] = next(self.ids)
            self.proposal, self.result, self.goal = p, None, None
            self.state, self.phase, self.message = "PROPOSED", "", p["message"]
            self._log("warn" if p["reason"] != "clear" else "info",
                      f"Destination ({x:.2f}, {y:.2f}): {p['reason']}. {p['message']}")
            return self._public_proposal()

    def confirm(self, proposal_id):
        with self.lock:
            p = self.proposal
            if self.state != "PROPOSED" or not p or p["id"] != proposal_id:
                raise BusyError("That suggestion is no longer current. Choose the destination again.")
            if p["reason"] == "unreachable":
                raise BusyError("There is no reachable spot to drive to.")
            self.goal = p["pose"]
            self.path = [tuple(q) for q in p["path"]]
            self.seg, self.xy_latched, self.result = 0, False, None
            self.total = self.remaining = _path_len(self.path)
            self.state, self.phase, self.message = "NAVIGATING", "Driving", "Driving to the parking spot."
            self._log("info", f"Started: parking at ({self.goal['x']:.2f}, {self.goal['y']:.2f}), "
                              f"{self.total:.1f} m of path.")

    def cancel(self):
        with self.lock:
            if self.state in ACTIVE:
                self._finish("CANCELED", "Canceled by operator. The cart stopped where it is.")
            elif self.state in ("PROPOSED", "BLOCKED"):
                self.state, self.message, self.proposal, self.goal = "IDLE", "Ready.", None, None
                self._log("info", "Suggestion discarded.")

    def stop(self):
        with self.lock:
            self.robot["v"] = self.robot["w"] = 0.0
            self._finish("STOPPED", "Stopped by operator (software stop).", level="warn")
            self.proposal = None

    # Simulation helpers (mock only)
    def sim_box_at_spot(self):
        with self.lock:
            spot = self.goal or (self.proposal or {}).get("pose")
            if not spot:
                raise BusyError("Choose a destination first.")
            x, y = spot["x"], spot["y"]
            self.world.boxes.append((round(x - 0.25, 3), round(y - 0.25, 3), round(x + 0.25, 3), round(y + 0.25, 3)))
            self.world.rebuild()
            self._log("warn", "Simulated a box (0.5 m) in the parking spot.")

    def sim_clear_boxes(self):
        with self.lock:
            self.world.boxes.clear()
            self.world.rebuild()
            self._log("info", "Simulated boxes removed.")

    # ---- simulation loop -------------------------------------------------------
    def _loop(self):
        last = time.monotonic()
        while True:
            time.sleep(TICK)
            now = time.monotonic()
            dt, last = now - last, now
            with self.lock:
                self._step(now, dt)

    def _step(self, now, dt):
        r = self.robot
        if self.state == "NAVIGATING":
            self._drive(now)
        elif self.state == "WAITING_OBSTACLE":
            r["v"] = r["w"] = 0.0
            if self.world.pose_cost(self.goal["x"], self.goal["y"], self.goal["yaw"]) < 100:
                self.state, self.phase, self.wait_until = "NAVIGATING", "Driving", None
                self.message = "Parking spot is clear again. Continuing."
                self._log("info", "Parking spot cleared, continuing.")
            elif now >= self.wait_until:
                self.wait_until = None
                self.state, self.phase = "BLOCKED", ""
                self.message = (f"The parking spot stayed blocked for {WAIT_OBSTACLE:.0f} s. "
                                "Find another spot or cancel.")
                self._log("error", "Parking spot still blocked: gave up waiting.")
        elif self.state == "SETTLING":
            r["v"] = r["w"] = 0.0
            self.settle_samples.append((self.est["x"], self.est["y"], self.est["yaw"]))
            if now - self.settle_since >= SETTLE_HOLD:
                self._settle_verdict()
        else:
            r["v"] = r["w"] = 0.0

        r["yaw"] = geo.wrap(r["yaw"] + r["w"] * dt)
        r["x"] += r["v"] * math.cos(r["yaw"]) * dt
        r["y"] += r["v"] * math.sin(r["yaw"]) * dt
        self.est = {"x": r["x"] + random.gauss(0, POSE_NOISE), "y": r["y"] + random.gauss(0, POSE_NOISE),
                    "yaw": geo.wrap(r["yaw"] + random.gauss(0, 0.004)), "v": r["v"], "w": r["w"]}

    def _drive(self, now):
        r, g = self.robot, self.goal
        dist = math.hypot(g["x"] - r["x"], g["y"] - r["y"])

        # Watch the parking spot itself (temporary obstacles from the lidars).
        if now - self.last_check > 0.5:
            self.last_check = now
            if dist < CHECK_DIST and self.world.pose_cost(g["x"], g["y"], g["yaw"]) >= 100:
                r["v"] = r["w"] = 0.0
                self.state, self.phase, self.wait_until = "WAITING_OBSTACLE", "Waiting for the spot", now + WAIT_OBSTACLE
                self.message = "Something is in the parking spot. Waiting for it to clear."
                self._log("warn", "Parking spot occupied: stopped and waiting.")
                return

        if not self.xy_latched:
            target, self.remaining = self._lookahead(r["x"], r["y"])
            alpha = geo.wrap(math.atan2(target[1] - r["y"], target[0] - r["x"]) - r["yaw"])
            if dist < XY_TOL or (dist < PASS_TOL and abs(alpha) > math.pi / 2):
                self.xy_latched, self.phase = True, "Aligning heading"
                self.remaining = 0.0
            elif abs(alpha) > 1.0:
                r["v"], r["w"] = 0.0, math.copysign(W_MAX, alpha)     # turn toward the path first
            else:
                v = max(V_MIN, min(V_MAX, dist * 0.6))
                r["v"] = v
                r["w"] = max(-0.8, min(0.8, v * 2 * math.sin(alpha) / LOOKAHEAD))
        if self.xy_latched:
            err = geo.wrap(g["yaw"] - r["yaw"])
            r["v"] = 0.0
            if abs(err) < YAW_TOL:
                r["w"] = 0.0
                self.state, self.phase = "SETTLING", "Settling"
                self.settle_since, self.settle_samples = now, []
            else:
                w = max(-W_MAX, min(W_MAX, 1.5 * err))
                r["w"] = math.copysign(max(abs(w), W_MIN), w)

    def _lookahead(self, x, y):
        P = self.path
        best = (math.inf, self.seg, 0.0)
        for s in range(self.seg, min(self.seg + 3, len(P) - 1)):
            (ax, ay), (bx, by) = P[s], P[s + 1]
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy or 1e-9
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2))
            d = math.hypot(x - ax - t * dx, y - ay - t * dy)
            if d < best[0]:
                best = (d, s, t)
        _, s, t = best
        self.seg = s
        (ax, ay), (bx, by) = P[s], P[s + 1]
        cx, cy = ax + t * (bx - ax), ay + t * (by - ay)
        need, total, target = LOOKAHEAD, 0.0, None
        for k in range(s + 1, len(P)):
            nx, ny = P[k]
            seg = math.hypot(nx - cx, ny - cy)
            if target is None:
                if seg >= need and seg > 1e-9:
                    target = (cx + (nx - cx) * need / seg, cy + (ny - cy) * need / seg)
                else:
                    need -= seg
            total += seg
            cx, cy = nx, ny
        return target or P[-1], total

    def _settle_verdict(self):
        n = len(self.settle_samples) or 1
        mx = sum(s[0] for s in self.settle_samples) / n
        my = sum(s[1] for s in self.settle_samples) / n
        myaw = math.atan2(sum(math.sin(s[2]) for s in self.settle_samples),
                          sum(math.cos(s[2]) for s in self.settle_samples))
        g = self.goal
        exy = math.hypot(mx - g["x"], my - g["y"])
        eyaw = abs(geo.wrap(myaw - g["yaw"]))
        self.result = {"pos_err_cm": round(exy * 100, 1), "yaw_err_deg": round(math.degrees(eyaw), 1)}
        if exy <= ACCEPT_XY and eyaw <= ACCEPT_YAW:
            self._finish("PARKED", f"Parked. Off by {exy * 100:.1f} cm and {math.degrees(eyaw):.1f}°.")
        else:
            self._finish("ACCEPTED_WITH_ERROR",
                         f"Stopped near the spot instead of making small corrections "
                         f"(off by {exy * 100:.1f} cm, {math.degrees(eyaw):.1f}°).", level="warn")

    # ---- helpers ---------------------------------------------------------------
    def _finish(self, state, message, level="info"):
        self.robot["v"] = self.robot["w"] = 0.0
        self.state, self.phase, self.message = state, "", message
        self.wait_until = None
        self.path, self.remaining = [], 0.0
        self._log(level, message)

    def _public_proposal(self):
        return None if not self.proposal else {k: v for k, v in self.proposal.items() if k != "path"}

    def _log(self, level, text):
        self.log_seq += 1
        self.log.appendleft({"seq": self.log_seq, "t": time.strftime("%H:%M:%S"), "level": level, "text": text})


def _path_len(path):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
