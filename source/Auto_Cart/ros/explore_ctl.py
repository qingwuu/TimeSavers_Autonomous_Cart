#!/usr/bin/env python3
"""Start / stop / reset exploration on the REAL cart. The UI's buttons and Claude's chat commands both use this,
so they always control the same processes (pid and state files in ~/Auto_Cart/run/).

  python3 ros/explore_ctl.py status         what is running, why it stopped
  python3 ros/explore_ctl.py check          the start checks only (nothing is started, nothing moves)
  python3 ros/explore_ctl.py start          checks, then: cart_base (if not running), watchdog, /cart_enable, explore.py
  python3 ros/explore_ctl.py stop           kill explore, cancel Nav2, zero velocity, disable the Arduino (D)
  python3 ros/explore_ctl.py reset          stop + clear the SLAM map + clear both costmaps (next start begins from zero)
  python3 ros/explore_ctl.py set-point A    save where the cart is now as place A (nothing starts)

Position A: Start saves the cart's map pose as point "A" in maps/explore_points.yaml (NOT ros/places.py's
maps/places.yaml: A-to-B driving keeps its own places), unless this map already has one; Reset removes it. When
explore.py saves its map, A is also written next to it as maps/<name>_points.yaml. The UI draws the points.

Needs running already (not started here): the lidars (lidars_real.launch.py), and the rest of the stack
(CART_NO_LIDARS=1 explore_real.launch.py without its cart_base, or the same parts started by hand): scan_filter,
SLAM, Nav2, safety chain.

cart_base: the first time the Arduino port is opened after the Arduino is plugged in / the Jetson boots, the Arduino
resets. So this script starts cart_base only if it already ran once since boot (run/port_ok holds this boot's id,
written when cart_base was started here, or by hand: `explore_ctl.py port-ok` after starting it with motor power off).
"""
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
RUN = REPO / "run"
LOGS = Path.home() / "jetson-test-logs"
STATE = RUN / "explore.state"
LOCK = RUN / "ctl.lock"
PORT_OK = RUN / "port_ok"
ROS_SETUP = "source /opt/ros/jazzy/setup.bash"
CORNERS = ("front_left", "front_right", "rear_left", "rear_right")
MAX_HOURS = 0.25
PROCS = {  # name -> (pidfile, cmdline fragment that identifies it)
    "explore": (RUN / "explore.pid", "ros/explore.py"),
    "guard": (RUN / "guard.pid", "ros/explore_guard.py"),
    "base": (RUN / "base.pid", "ros/cart_base.py"),
}
_lock = threading.Lock()


# ---------------------------------------------------------------- processes and state files

def _cmdline(pid):
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode()
    except OSError:
        return ""


def find(name):
    """pid of a running process (pidfile first, else any process whose command line matches)."""
    pidfile, frag = PROCS[name]
    try:
        pid = int(pidfile.read_text())
        if frag in _cmdline(pid):
            return pid
    except (OSError, ValueError):
        pass
    for d in Path("/proc").iterdir():
        if d.name.isdigit() and int(d.name) != os.getpid():
            c = _cmdline(int(d.name))
            if c.startswith("python3") and frag in c and "explore_ctl" not in c:
                return int(d.name)
    return None


def spawn(name, cmd, log):
    """Start a detached process (own session, survives the UI / Claude's shell), remember its pid."""
    RUN.mkdir(exist_ok=True)
    env = dict(os.environ, CART_REAL="1")
    with open(log, "ab") as f:
        p = subprocess.Popen(["bash", "-c", f"{ROS_SETUP} && cd {REPO} && exec {cmd}"], stdin=subprocess.DEVNULL,
                             stdout=f, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    PROCS[name][0].write_text(str(p.pid))
    return p.pid


def kill(name, sig=signal.SIGINT, wait=5.0):
    pid = find(name)
    if pid is None:
        return False
    try:
        os.kill(pid, sig)
        t = time.time() + wait
        while time.time() < t and find(name) == pid:
            time.sleep(0.1)
        if find(name) == pid:
            os.kill(pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    return True


def read_state():
    try:
        return json.loads(STATE.read_text())
    except (OSError, ValueError):
        return {"state": "idle"}


def write_state(**kw):
    RUN.mkdir(exist_ok=True)
    s = read_state()
    s.update(kw, updated=time.time())
    tmp = STATE.with_suffix(".tmp")
    tmp.write_text(json.dumps(s))
    tmp.replace(STATE)
    return s


# Points of the exploration in progress (A = where it started). Kept apart from maps/places.yaml (ros/places.py,
# the A-to-B driving), so exploring never changes A-to-B's places. A saved map gets its own copy: <map>_points.yaml
PLACES = REPO / "maps" / "explore_points.yaml"


def load_places():
    import yaml
    try:
        return yaml.safe_load(PLACES.read_text()) or {}
    except (OSError, ValueError):
        return {}


def save_place(name, pose):
    """pose None removes the place."""
    import yaml
    places = load_places()
    if pose is None:
        places.pop(name, None)
    else:
        places[name] = pose
    tmp = PLACES.with_suffix(".tmp")
    tmp.write_text(yaml.safe_dump(places))
    tmp.replace(PLACES)


def boot_id():
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def port_ok():
    try:
        return PORT_OK.read_text().strip() == boot_id()
    except OSError:
        return False


def mark_port_ok():
    RUN.mkdir(exist_ok=True)
    PORT_OK.write_text(boot_id())


# ---------------------------------------------------------------- ROS helpers (own context, so the UI's node is untouched)

class Ros:
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        self.rclpy = rclpy
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(f"explore_ctl_{os.getpid()}", context=self.ctx, start_parameter_services=False)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)

    def spin(self, seconds, until=None):
        t = time.time() + seconds
        while time.time() < t:
            self.ex.spin_once(timeout_sec=0.05)
            if until and until():
                return True
        return bool(until and until())

    def latest(self, msg_type, topics, seconds, qos=None):
        from rclpy.qos import qos_profile_sensor_data
        got = {}
        subs = [self.node.create_subscription(msg_type, t, lambda m, t=t: got.__setitem__(t, (time.time(), m)),
                                              qos or qos_profile_sensor_data) for t in topics]
        self.spin(seconds, lambda: len(got) == len(topics))
        for s in subs:
            self.node.destroy_subscription(s)
        return got

    def call(self, srv_type, name, request, timeout=3.0):
        cli = self.node.create_client(srv_type, name)
        try:
            if not cli.wait_for_service(timeout_sec=timeout):
                return None
            fut = cli.call_async(request)
            self.spin(timeout, fut.done)
            return fut.result() if fut.done() else None
        finally:
            self.node.destroy_client(cli)

    def publish(self, msg_type, topic, msg, times=1, wait_sub=2.0, period=0.05):
        pub = self.node.create_publisher(msg_type, topic, 10)
        self.spin(wait_sub, lambda: pub.get_subscription_count() > 0)
        subs = pub.get_subscription_count()
        for _ in range(times):
            pub.publish(msg)
            self.spin(period)
        self.node.destroy_publisher(pub)
        return subs

    def close(self):
        self.ex.shutdown()
        self.node.destroy_node()
        self.rclpy.try_shutdown(context=self.ctx)


def map_pose(ros, seconds=5.0):
    """The cart's pose in the map frame {x, y, yaw} (from SLAM's map -> base_link), or None."""
    import math
    from tf2_ros import Buffer, TransformListener
    buf = Buffer()
    listener = TransformListener(buf, ros.node)
    try:
        if not ros.spin(seconds, lambda: buf.can_transform("map", "base_link", ros.rclpy.time.Time())):
            return None
        t = buf.lookup_transform("map", "base_link", ros.rclpy.time.Time()).transform
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return {"x": round(t.translation.x, 3), "y": round(t.translation.y, 3), "yaw": round(yaw, 3)}
    finally:
        listener.unregister()


def cart_status(ros, seconds=1.5):
    """cart_base's /cart/status (drive_state 0 disabled / 1 enabled / 2 e-stop latched / 3 braking, estop_active)."""
    from rclpy.qos import QoSProfile
    from std_msgs.msg import String
    got = ros.latest(String, ["/cart/status"], seconds, QoSProfile(depth=1))
    if not got:
        return None
    try:
        return json.loads(got["/cart/status"][1].data)
    except ValueError:
        return None


# ---------------------------------------------------------------- checks / start / stop / reset

def checks(ros, need_base=True):
    """Problems that block a start (empty list: ready). Nothing is started and nothing moves."""
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import LaserScan
    problems = []
    if find("explore"):
        problems.append("Exploration is already running (Stop it first).")
    now = time.time()
    # the Jetson is busy and a Python subscriber drops big best-effort scans: a lidar counts as alive when its raw
    # or its filtered scan (from scan_filter) arrives, with one second try for the missing ones
    want = [f"/scan_{c}" for c in CORNERS] + [f"/scan_{c}/filtered" for c in CORNERS] + ["/scan"]
    scans = ros.latest(LaserScan, want, 3.0)
    missing = [t for t in want if t not in scans]
    if missing:
        scans.update(ros.latest(LaserScan, missing, 3.0))
    dead = [c.replace("_", "-") for c in CORNERS if f"/scan_{c}" not in scans and f"/scan_{c}/filtered" not in scans]
    if dead:
        problems.append(f"Lidar not publishing: {', '.join(dead)}.")
    elif "/scan" not in scans:
        problems.append("No merged /scan: scan_filter is not running.")
    r = ros.call(GetState, "/bt_navigator/get_state", GetState.Request(), 6.0)   # busy Jetson: slow answers
    if r is None:
        # the answer can get lost on the busy Jetson (bt_navigator logs "failed to send response to
        # /bt_navigator/get_state (timeout)", 2026-12-07): ask once more, then accept the navigate_to_pose action
        # server being there as "running"
        r = ros.call(GetState, "/bt_navigator/get_state", GetState.Request(), 6.0)
    if r is None and ros.spin(3.0, lambda: any(n == "/navigate_to_pose/_action/send_goal"
                                               for n, _ in ros.node.get_service_names_and_types())):
        r = type("Up", (), {"current_state": type("S", (), {"label": "active"})()})()
    if r is None or r.current_state.label != "active":
        problems.append("Nav2 is not running (bt_navigator " + ("not found" if r is None else r.current_state.label)
                        + ").")
    base = find("base")
    if not base and not port_ok():
        problems.append("The cart driver (cart_base) is not running, and the Arduino port has not been opened since "
                        "boot: opening it resets the Arduino. Turn the motor power off and ask Claude to start the "
                        "driver once.")
    if base:
        st = cart_status(ros)
        if st is None:
            problems.append("The cart driver is running but reports no Arduino status.")
        elif st.get("estop_active"):
            problems.append("The E-stop is pressed: release it first.")
        m = ros.latest(OccupancyGrid, ["/map"], 2.0, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if not m:
            problems.append("No SLAM map (/map) yet.")
    return problems


def start(name=None, max_hours=MAX_HOURS):
    """Returns (ok, message). Starts cart_base if needed, the watchdog, enables the Arduino, starts explore.py."""
    from std_msgs.msg import Empty
    with _lock:
        ros = Ros()
        try:
            problems = checks(ros)
            if problems:
                return False, " ".join(problems)
            stamp = time.strftime("%Y%m%d_%H%M")
            name = name or f"explore_{stamp}"
            if not find("base"):
                write_state(state="starting", reason="starting the cart driver")
                spawn("base", "python3 ros/cart_base.py --ros-args -p max_speed:=0.3", LOGS / f"cart_base_{stamp}.log")
                mark_port_ok()
                if cart_status(ros, 10.0) is None:
                    write_state(state="error", reason="the cart driver started but reports no Arduino status")
                    return False, "The cart driver started but reports no Arduino status (see its log)."
            guard_log = LOGS / f"guard_{name}.log"
            kill("guard")
            spawn("guard", "python3 ros/explore_guard.py", guard_log)
            if ros.publish(Empty, "/cart_enable", Empty()) == 0:
                return False, "Nobody listens on /cart_enable (cart driver?)."
            # the Arduino answers E within ~0.1 s, but /cart/status can lag a few seconds on the busy Jetson: on
            # 2026-12-07 Start read the old "latched" state 0.3 s after a successful enable and refused. Look again
            # for up to 6 s before calling it latched.
            st, until = None, time.time() + 6.0
            while time.time() < until:
                st = cart_status(ros, 2.0)
                if st and st.get("drive_state") != 2:
                    break
                time.sleep(0.5)
            if not st or st.get("drive_state") == 2:
                kill("guard")
                write_state(state="error", reason="the Arduino did not unlatch (E-stop still latched?)")
                return False, "The Arduino stayed latched after enable: is the E-stop released?"
            # Position A = where the exploration of this map started. Kept when exploration is started again on
            # the same map (same boot, no Reset since); a Reset or a reboot (new SLAM map) records it anew.
            note = ""
            s = read_state()
            if not (s.get("start_pose") and s.get("start_boot") == boot_id()):
                pose = map_pose(ros)
                if pose:
                    pose.update(map=name, time=time.strftime("%Y-%m-%d %H:%M:%S"))
                    save_place("A", pose)
                    write_state(start_pose=pose, start_boot=boot_id())
                    note = f" Start position saved as A ({pose['x']:.2f}, {pose['y']:.2f})."
                else:
                    note = " Could not read the cart's map position: A not saved."
            log = LOGS / f"explore_{name}.log"
            spawn("explore", f"python3 ros/explore.py --name {name} --no-stop --max-hours {max_hours}", log)
            write_state(state="exploring", reason="", started=time.time(), name=name, log=str(log),
                        guard_log=str(guard_log), max_hours=max_hours)
            return True, f"Exploration started ({name})." + note
        finally:
            ros.close()


def stop(reason="stopped by user", hard=False):
    """Kill explore, cancel Nav2's tasks, send zero velocity, disable the Arduino (D). hard: also stop cart_base."""
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Empty
    if hard:
        kill("base")   # first: cart_base sends D when it exits, and nothing re-enables the Arduino by itself
    was = find("explore")
    kill("explore", wait=3.0)
    ros = Ros()
    try:
        for action in ("navigate_to_pose", "follow_path", "spin", "backup", "drive_on_heading", "compute_path_to_pose"):
            ros.call(CancelGoal, f"/{action}/_action/cancel_goal", CancelGoal.Request(), 0.5)
        ros.publish(Twist, "/cmd_vel_safe", Twist(), times=10, wait_sub=0.5)
        ros.publish(Empty, "/cart_disable", Empty(), wait_sub=0.5)
    finally:
        ros.close()
    if os.getpid() != (find("guard") or -1):
        kill("guard")
    s = read_state()
    if was or s.get("state") in ("exploring", "starting"):
        write_state(state="stopped", reason=reason, stopped=time.time())
    return True, "Exploration stopped." if was else "Nothing was exploring; sent stop anyway."


def reenable():
    """After the E-stop (latched) or the UI's STOP (disabled): unlock the Arduino again (/cart_enable) so Go to A / B
    and Start work. Nothing moves: enabling only lets later commands through. Refused while the E-stop is pressed."""
    from std_msgs.msg import Empty
    if not find("base"):
        return False, "The cart driver (cart_base) is not running: Start exploration starts it."
    ros = Ros()
    try:
        st = cart_status(ros, 3.0)
        if st is None:
            return False, "No status from the cart driver (Arduino?)."
        if st.get("estop_active"):
            return False, "The E-stop is still pressed: release it first, then press Re-enable."
        if st.get("drive_state") == 1:
            return True, "The cart is already enabled."
        if ros.publish(Empty, "/cart_enable", Empty()) == 0:
            return False, "Nobody listens on /cart_enable (cart driver?)."
        until = time.time() + 6.0   # /cart/status can lag a few seconds on the busy Jetson (see start())
        while time.time() < until:
            st = cart_status(ros, 2.0)
            if st and st.get("drive_state") == 1:
                return True, "Re-enabled: the cart takes commands again (Go to A / B, Start)."
            time.sleep(0.5)
        return False, "The Arduino did not report enabled (E-stop still latched?)."
    finally:
        ros.close()


def reset():
    """Stop, then clear the SLAM map and both costmaps."""
    from nav2_msgs.srv import ClearEntireCostmap
    from slam_toolbox.srv import Reset
    stop("reset by user")
    ros = Ros()
    try:
        bad = []
        if ros.call(Reset, "/slam_toolbox/reset", Reset.Request(pause_new_measurements=False), 5.0) is None:
            bad.append("SLAM map")
        for c in ("global_costmap/clear_entirely_global_costmap", "local_costmap/clear_entirely_local_costmap"):
            if ros.call(ClearEntireCostmap, "/" + c, ClearEntireCostmap.Request(), 3.0) is None:
                bad.append(c.split("/")[0].replace("_", " "))
    finally:
        ros.close()
    write_state(state="idle", reason="reset: map and costmaps cleared" if not bad else
                "reset, but could not clear: " + ", ".join(bad), name=None, started=None,
                start_pose=None, start_boot=None)   # the next Start records a new A
    save_place("A", None)   # A belonged to the map that was just erased
    for f in ("explore_trail.json", "explore_seen.npz", "explore_memory.json"):   # explore.py's trail / seen
        # cells / visited spots: that map's too
        (RUN / f).unlink(missing_ok=True)
    return not bad, "Reset done: the next Start begins from an empty map." if not bad else \
        "Stopped, but could not clear: " + ", ".join(bad) + " (is the stack running?)"


def _tail(path, n=200):
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 20000))
            return f.read().decode(errors="replace").splitlines()[-n:]
    except (OSError, TypeError):
        return []


def status():
    """{state: idle|starting|exploring|stopped|error, reason, elapsed_s, goal, last, name, ...}. Also notices when
    explore.py ended by itself and records why (done / timed out / watchdog / exited)."""
    s = read_state()
    running = find("explore")
    if s.get("state") == "exploring" and not running:
        lines = _tail(s.get("log"))
        guard = [l for l in _tail(s.get("guard_log")) if "HARD STOP" in l]
        text = "\n".join(lines)
        stopped = [l for l in lines if "STOPPED: " in l]   # explore.py stopped itself and says why
        if guard:
            why = "watchdog: " + guard[-1].split("HARD STOP:", 1)[-1].strip()
        elif stopped:   # "stuck: obstacle at (x, y), ... (camera)" / "all frontiers blacklisted (...)"
            why = stopped[-1].split("STOPPED: ", 1)[1].strip()
        elif "No frontiers left" in text:
            why = "done: no frontiers left"
        elif "still exploring after" in text:
            why = "timed out"
        else:
            why = "explore.py exited (see its log)"
        saved = [l for l in lines if "map saved:" in l]
        if saved:
            base = saved[-1].split("map saved:", 1)[1].strip()
            why += "; map saved as " + base
            if "A" in load_places():   # keep A with the saved map, for a later "go to A" on it
                import yaml
                Path(base[:-5] + "_points.yaml").write_text(yaml.safe_dump({"A": load_places()["A"]}))
        s = write_state(state="stopped", reason=why, stopped=time.time())
        kill("guard")
    out = dict(s, places=load_places(), running=bool(running), base_running=bool(find("base")), guard_running=bool(find("guard")))
    if s.get("state") == "exploring" and s.get("started"):
        out["elapsed_s"] = time.time() - s["started"]
    lines = _tail(s.get("log"), 400) if s.get("log") else []
    goals = [l for l in lines if "going to (" in l]
    if goals:
        g = goals[-1].split("going to ", 1)[1]
        out["goal"] = g.split(")", 1)[0] + ")"
    msgs = [l for l in lines if "[INFO]" in l or "[WARN]" in l]
    if msgs:
        out["last"] = msgs[-1].split("]: ", 1)[-1][:160]
    return out


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "status"
    if cmd == "status":
        print(json.dumps(status(), indent=1))
    elif cmd == "check":
        ros = Ros()
        try:
            p = checks(ros)
        finally:
            ros.close()
        print("READY" if not p else "NOT READY:\n- " + "\n- ".join(p))
    elif cmd == "set-point":
        name = sys.argv[2] if len(sys.argv) > 2 else "A"
        ros = Ros()
        try:
            pose = map_pose(ros)
        finally:
            ros.close()
        if not pose:
            print("No map -> base_link transform (SLAM not running?): nothing saved")
            sys.exit(1)
        pose.update(map=read_state().get("name"), time=time.strftime("%Y-%m-%d %H:%M:%S"))
        save_place(name, pose)
        if name == "A":
            write_state(start_pose=pose, start_boot=boot_id())
        print(f"{name} saved: {pose}")
    elif cmd == "port-ok":
        mark_port_ok()
        print("marked: cart_base may be (re)started without asking for this boot")
    elif cmd in ("start", "stop", "reset"):
        ok, msg = {"start": start, "stop": stop, "reset": reset}[cmd]()
        print(msg)
        sys.exit(0 if ok else 1)
    else:
        print(__doc__)
        sys.exit(2)


if __name__ == "__main__":
    main()
