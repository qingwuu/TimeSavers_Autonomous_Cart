"""Cart navigation UI (draft). Run: python app.py  ->  open http://127.0.0.1:8080

On the Jetson use --host 0.0.0.0 so phones/laptops on the same Wi-Fi can open it.
"""
import argparse
import os
import sys
import threading
from functools import wraps

from flask import Flask, jsonify, render_template, request

import geometry as geo
from mock_backend import BusyError, MockBackend

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MAP = os.path.join(HERE, "maps", "workshop_a2m12.yaml")

app = Flask(__name__)
backend = None


def _body():
    return request.get_json(silent=True) or {}


@app.get("/")
def index():
    return render_template("index.html", read_only=app.config.get("READ_ONLY", False))


@app.get("/api/map")
def api_map():
    return jsonify(backend.get_map())


@app.get("/api/config")
def api_config():
    return jsonify(backend.get_config())


@app.get("/api/camera_marks")
def api_camera_marks():
    """Obstacles the camera layer remembers ({points: [x0, y0, ...], cell, age_s}), polled by the page every ~2 s
    on its own so the fast /api/state stays small."""
    get = getattr(backend, "get_camera_marks", None)
    return jsonify(get() if get else {"points": [], "cell": None, "age_s": None})


@app.get("/api/state")
def api_state():
    if app.config.get("READ_ONLY", False) and request.args.get("compact") == "1":
        return jsonify(backend.get_state(compact=True))
    return jsonify(backend.get_state())


def simulator_only(handler):
    @wraps(handler)
    def guarded(*args, **kwargs):
        if app.config.get("READ_ONLY", False):
            return jsonify(error="Live telemetry is read-only."), 405
        return handler(*args, **kwargs)
    return guarded


@app.post("/api/propose")
@simulator_only
def api_propose():
    b = _body()
    try:
        x, y = float(b["x"]), float(b["y"])
        yaw = None if b.get("yaw") is None else float(b["yaw"])
    except (KeyError, TypeError, ValueError):
        return jsonify(error="x and y are required numbers."), 400
    try:
        return jsonify(backend.propose(x, y, yaw))
    except BusyError as e:
        return jsonify(error=str(e)), 409


@app.post("/api/confirm")
@simulator_only
def api_confirm():
    try:
        backend.confirm(int(_body().get("id", -1)))
        return jsonify(ok=True)
    except BusyError as e:
        return jsonify(error=str(e)), 409


@app.post("/api/cancel")
@simulator_only
def api_cancel():
    backend.cancel()
    return jsonify(ok=True)


@app.post("/api/stop")
@simulator_only
def api_stop():
    backend.stop()
    return jsonify(ok=True)


@app.post("/api/sim/box")
@simulator_only
def api_sim_box():
    try:
        backend.sim_box_at_spot()
        return jsonify(ok=True)
    except BusyError as e:
        return jsonify(error=str(e)), 409


@app.post("/api/sim/clear")
@simulator_only
def api_sim_clear():
    backend.sim_clear_boxes()
    return jsonify(ok=True)


# ---------- exploration control (real cart) ----------
# Same code and pid/state files as Claude's chat commands (ros/explore_ctl.py), so both control one process.
# These routes are the only ones that act on the real cart in live mode; the UI only listens on 127.0.0.1.
# The repo's ros/ folder: next to this ui/ folder, or ~/Auto_Cart/ros for a deployed copy (CART_REPO overrides).
_ROS = os.path.join(os.environ.get("CART_REPO") or (os.path.dirname(HERE) if os.path.isfile(
    os.path.join(os.path.dirname(HERE), "ros", "explore_ctl.py")) else os.path.expanduser("~/Auto_Cart")), "ros")
sys.path.insert(0, _ROS)
_explore_busy = threading.Lock()


def _ctl():
    import explore_ctl
    return explore_ctl


def _explore_action(fn, *args):
    if not _explore_busy.acquire(blocking=False):
        return jsonify(ok=False, message="Another exploration command is still running."), 409
    try:
        ok, message = fn(*args)
    except Exception as e:  # report instead of a bare 500, the operator must see why
        ok, message = False, f"{type(e).__name__}: {e}"
    finally:
        _explore_busy.release()
    return jsonify(ok=ok, message=message, status=_ctl().status()), (200 if ok else 409)


@app.get("/api/explore/status")
def api_explore_status():
    return jsonify(_ctl().status())


@app.get("/api/explore/check")
def api_explore_check():
    """The start checks only: nothing is started and nothing moves."""
    ctl = _ctl()
    ros = ctl.Ros()
    try:
        problems = ctl.checks(ros)
    finally:
        ros.close()
    return jsonify(ready=not problems, problems=problems)


@app.post("/api/explore/start")
def api_explore_start():
    return _explore_action(_ctl().start)


@app.post("/api/explore/stop")
def api_explore_stop():
    # never refused because another command is busy: Stop must always get through
    ok, message = _ctl().stop("stopped by user (UI)")
    return jsonify(ok=ok, message=message, status=_ctl().status())


@app.post("/api/explore/reset")
def api_explore_reset():
    return _explore_action(_ctl().reset)


@app.post("/api/cart/enable")
def api_cart_enable():
    """Re-enable after the E-stop or STOP (explore_ctl.reenable): nothing moves, later commands get through."""
    if not app.config["READ_ONLY"]:
        return jsonify(ok=False, message="Live mode only."), 409
    return _explore_action(_ctl().reenable)


# ---------- A to B (real cart, after exploration): ros/goto_ab.py ----------
# Record B = the cart's pose now; Go to A / Go to B / Cancel. Either button on the cart also sends it to A.
# The node refuses while exploration runs. The top STOP (explore stop) cancels a trip too (it cancels navigate_to_pose).

def _ab():
    import goto_ab
    return goto_ab


@app.get("/api/ab/status")
def api_ab_status():
    if app.config["READ_ONLY"]:
        _ab().ensure_node()   # keeps the cart buttons working while the UI runs
    return jsonify(_ab().ui_status())


@app.post("/api/ab/<cmd>")
def api_ab_command(cmd):
    if not app.config["READ_ONLY"]:
        return jsonify(ok=False, message="A to B drives the real cart: live mode only."), 409
    ros = _ctl().Ros()
    try:
        ok, message = _ab().ui_command(cmd, ros)
    except Exception as e:  # report instead of a bare 500
        ok, message = False, f"{type(e).__name__}: {e}"
    finally:
        ros.close()
    return jsonify(ok=ok, message=message, status=_ab().ui_status()), (200 if ok else 409)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default=DEFAULT_MAP, help="map .yaml from map_saver / slam_toolbox")
    ap.add_argument("--speck-cells", type=int, default=6,
                    help="clear isolated obstacle blobs up to this many map cells (0 = keep all)")
    ap.add_argument("--plan-factor", type=int, default=3, help="planning grid = map resolution x this")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=int(os.environ.get("PORT", 8080)))
    ap.add_argument("--mode", choices=("sim", "live"), default="sim")
    ap.add_argument("--map-topic", default="/map")
    ap.add_argument("--map-volatile", action="store_true", help="for a volatile map publisher")
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--base-frame", default="base_link")
    ap.add_argument("--odom-topic", default="/odom")
    ap.add_argument("--path-topic", default="/plan", help="nav_msgs/Path in the map frame ('' to skip)")
    ap.add_argument("--scan-topics", default="/scan",
                    help="comma-separated sensor_msgs/LaserScan topics drawn as live points ('' to skip)")
    ap.add_argument("--memory-topic", default="/costmap_points",
                    help="sensor_msgs/PointCloud2 of remembered costmap obstacles ('' to skip)")
    ap.add_argument("--camera-topic", default="/global_costmap/camera_layer",
                    help="nav_msgs/OccupancyGrid of the camera costmap layer: what the camera marked ('' to skip)")
    ap.add_argument("--goal-topic", default="/goal_pose", help="geometry_msgs/PoseStamped goal ('' to skip)")
    ap.add_argument("--nav-status-topic", default="/navigate_to_pose/_action/status",
                    help="existing NavigateToPose status topic ('' to skip)")
    battery = ap.add_mutually_exclusive_group()
    battery.add_argument("--battery-topic", help="existing sensor_msgs/BatteryState")
    battery.add_argument("--battery-file", help="latest normalized battery sample JSON")
    args = ap.parse_args()

    global backend
    app.config["READ_ONLY"] = args.mode == "live"
    if app.config["READ_ONLY"]:
        from live_backend import LiveBackend

        backend = LiveBackend(args)
        try:
            _ab().ensure_node()   # the cart buttons (go to A) work from the moment the UI runs
        except Exception as e:
            print(f"A/B node not started: {e}")
    else:
        grid = geo.load_map_yaml(args.map)
        if args.speck_cells > 0:
            grid, n = geo.remove_specks(grid, args.speck_cells)
            print(f"Cleared {n} isolated obstacle specks (<= {args.speck_cells} cells).")
        backend = MockBackend(grid, geo.downsample(grid, args.plan_factor))
    try:
        app.run(host=args.host, port=args.port, threaded=True, debug=False)
    finally:
        if app.config["READ_ONLY"]:
            backend.close()


if __name__ == "__main__":
    main()
