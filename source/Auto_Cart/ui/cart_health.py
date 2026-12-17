"""Observe cart button feedback, ROS stream freshness, and mapped serial devices."""

import json
import math
import re
import threading
import time
from pathlib import Path

BUTTON_NAMES = {"estop": "E-stop", "home": "Home button"}
SENSOR_NAMES = {
    "sensor_msgs/msg/LaserScan": "LiDAR",
    "sensor_msgs/msg/Imu": "IMU",
    "sensor_msgs/msg/CameraInfo": "Camera",
    "sensor_msgs/msg/Range": "Range sensor",
    "sensor_msgs/msg/MagneticField": "Magnetometer",
    "sensor_msgs/msg/NavSatFix": "GNSS",
}


def sensor_label(msg_type, topic):
    name = SENSOR_NAMES[msg_type]
    tokens = set(re.findall(r"[a-z]+", topic.lower()))
    if msg_type == "sensor_msgs/msg/CameraInfo":
        if "depth" in tokens:
            return "Depth Camera"
        if tokens & {"color", "colour", "rgb"}:
            return "RGB Camera"
        if tokens & {"ir", "infra", "infrared"}:
            return "Infrared Camera"
    if msg_type == "sensor_msgs/msg/LaserScan":
        if tokens & {"combined", "fused", "merge", "merged"}:
            return "Combined LiDAR"
        if "back" in tokens:
            tokens.add("rear")
        ends = tokens & {"front", "rear"}
        sides = tokens & {"left", "right"}
        if len(ends) <= 1 and len(sides) <= 1 and (ends or sides):
            position = "-".join(sorted(ends) + sorted(sides)).capitalize()
            return f"{position} LiDAR"
        return "LiDAR (location unassigned)"
    return name


def timeout_for(entry):
    value = entry.get("timeout_s", 2)
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError("timeout_s must be a positive number")
    return value


def load_config(path):
    path = Path(path)
    if not path.exists():
        return {}, {}
    config = json.loads(path.read_text())
    if not isinstance(config, dict):
        raise ValueError("expected a JSON object")
    buttons, sensors = config.get("buttons", {}), config.get("sensors", {})
    if not isinstance(buttons, dict) or not isinstance(sensors, dict):
        raise ValueError("buttons and sensors must be objects keyed by button or ROS topic")

    for name, entry in buttons.items():
        if name not in BUTTON_NAMES or not isinstance(entry, dict):
            raise ValueError("button entries must be objects named estop or home")
        if not re.fullmatch(r"(?:/[A-Za-z_]\w*)+", str(entry.get("topic", "")), re.ASCII):
            raise ValueError(f"{name} requires an absolute ROS topic")
        if not re.fullmatch(r"[A-Za-z_]\w*/msg/[A-Za-z_]\w*", str(entry.get("type", ""))):
            raise ValueError(f"{name} requires a message type such as std_msgs/msg/Bool")
        if not re.fullmatch(r"[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*", str(entry.get("field", "data"))):
            raise ValueError(f"{name} has an invalid field path")
        active_value = entry.get("active_value")
        if type(active_value) is not bool and (type(active_value) is not int or active_value not in (0, 1)):
            raise ValueError(f"{name} requires an explicit active_value of true, false, 0 or 1")
        timeout_for(entry)

    for topic, entry in sensors.items():
        if not re.fullmatch(r"(?:/[A-Za-z_]\w*)+", topic, re.ASCII) or not isinstance(entry, dict):
            raise ValueError("sensor keys must be absolute ROS topics with object values")
        if entry.get("type") not in SENSOR_NAMES or not isinstance(entry.get("label"), str) or not entry["label"].strip():
            raise ValueError(f"{topic} needs a supported message type and a display label")
        if "device" in entry:
            device = entry["device"]
            if not isinstance(device, str) or Path(device).parent not in (
                Path("/dev/serial/by-id"), Path("/dev/serial/by-path"),
            ):
                raise ValueError(f"{topic} device must be a stable /dev/serial symlink")
        timeout_for(entry)
    return buttons, sensors


def button_value(message, field, active_value):
    try:
        value = message
        for part in field.split("."):
            value = value[part] if isinstance(value, dict) else getattr(value, part)
        if type(value) is not type(active_value) or value not in (0, 1):
            return None
    except (AttributeError, KeyError):
        return None
    return value == active_value


class CartHealth:
    def __init__(self, node, config_path, drawn_scans=(), shared_json_topic=None):
        from rclpy.event_handler import SubscriptionEventCallbacks
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosidl_runtime_py.utilities import get_message

        self.node = node
        self.drawn_scans = frozenset(drawn_scans)
        self.message_class = get_message
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        # Sensor badges use actual message arrival and publisher count. These
        # status-only subscriptions do not need the default console callbacks.
        self.sensor_events = SubscriptionEventCallbacks(use_default_callbacks=False)
        self.lock = threading.Lock()
        self.error = None
        try:
            buttons, sensors = load_config(config_path)
        except (OSError, ValueError) as exc:
            self.error = f"Invalid device status configuration. {exc}"
            buttons, sensors = {}, {}
        self.buttons = {
            name: {"label": label, **buttons.get(name, {})}
            for name, label in BUTTON_NAMES.items()
        }
        self.shared_json_buttons = {
            name: entry for name, entry in self.buttons.items()
            if entry.get("topic") == shared_json_topic and entry.get("type") == "std_msgs/msg/String"
        }
        self.sensors = sensors
        self.samples = {}
        self.states = {}
        self.last_refresh = 0
        self.subscriptions = {}
        self.subscription_errors = {}
        self.refresh()

    def receive_scan(self, topic):
        self.samples[topic] = (time.monotonic(), None)

    def receive_shared_json(self, data):
        now = time.monotonic()
        for name, entry in self.shared_json_buttons.items():
            self.samples[name] = (now, button_value(data, entry.get("field", "data"), entry["active_value"]))

    def subscribe(self, key, entry, *, button=False):
        if key in self.subscriptions or key in self.subscription_errors:
            return
        msg_type = entry["type"]

        def record(message):
            active = None
            if button:
                try:
                    data = json.loads(message.data) if msg_type == "std_msgs/msg/String" else message
                    active = button_value(data, entry.get("field", "data"), entry["active_value"])
                except (TypeError, ValueError):
                    pass
            self.samples[key] = (time.monotonic(), active)

        try:
            self.subscriptions[key] = self.node.create_subscription(
                self.message_class(msg_type), entry["topic"], record, self.qos,
                raw=not button, event_callbacks=None if button else self.sensor_events,
            )
        except (ImportError, AttributeError, RuntimeError, ValueError) as exc:
            self.subscription_errors[key] = f"Cannot subscribe to {msg_type}. {exc}"

    def refresh(self):
        now = time.monotonic()
        for topic, types in self.node.get_topic_names_and_types():
            if topic not in self.sensors and len(types) == 1 and types[0] in SENSOR_NAMES:
                msg_type = types[0]
                self.sensors[topic] = {"type": msg_type, "label": sensor_label(msg_type, topic)}

        button_rows = []
        for name, entry in self.buttons.items():
            if "topic" not in entry:
                button_rows.append({"button": name, "label": entry["label"], "status": "Not configured", "level": "unknown",
                                    "detail": "No verified ROS feedback topic configured"})
                continue
            if name not in self.shared_json_buttons:
                self.subscribe(name, entry, button=True)
            row = self.topic_state(name, entry, now)
            row["button"] = name
            if row["level"] == "ok":
                active = self.samples[name][1]
                if active is None:
                    row.update(status="Unknown", level="warn", detail="Invalid button feedback")
                elif name == "estop":
                    row.update(status="Active" if active else "Inactive", level="error" if active else "unknown")
                else:
                    row.update(status="Pressed" if active else "Released", level="warn" if active else "unknown")
            button_rows.append(row)

        sensor_rows = []
        for topic, entry in sorted(self.sensors.items()):
            entry = {**entry, "topic": topic}
            if topic not in self.drawn_scans or entry["type"] != "sensor_msgs/msg/LaserScan":
                self.subscribe(topic, entry)
            row = self.topic_state(topic, entry, now)
            if "device" in entry:
                path = Path(entry["device"])
                try:
                    present = path.is_char_device()
                except OSError:
                    row["detail"] = " · ".join(filter(None, (row["detail"], "Cannot check serial device")))
                else:
                    if not present:
                        row.update(status="USB device missing", level="error", detail=path.name)
            sensor_rows.append(row)

        with self.lock:
            self.states = {"buttons": button_rows, "sensors": sensor_rows, "error": self.error}
            self.last_refresh = now

    def topic_state(self, key, entry, now):
        topic = entry["topic"]
        status, level, detail = "Receiving", "ok", ""
        sample = self.samples.get(key)
        if key in self.subscription_errors:
            status, level, detail = "Subscription error", "error", self.subscription_errors[key]
        elif not self.node.count_publishers(topic):
            status, level = "No ROS publisher", "error"
            # A previous publisher's value must not reappear when discovery recovers.
            self.samples.pop(key, None)
        elif sample is None:
            status, level = "Waiting for data", "warn"
        elif now - sample[0] > timeout_for(entry):
            status, level, detail = "No recent data", "error", f"Last received {now - sample[0]:.1f} s ago"
        return {"label": entry["label"], "topic": topic, "status": status, "level": level, "detail": detail}

    def snapshot(self):
        with self.lock:
            states, refreshed = self.states, self.last_refresh
        if time.monotonic() - refreshed <= 3:
            return states
        return {
            group: [
                {**row, "status": "Unknown", "level": "unknown", "detail": "Monitor has stopped receiving updates"}
                for row in states[group]
            ]
            for group in ("buttons", "sensors")
        } | {"error": states["error"] or "Device monitor is stale"}
