"""Read-only diagnostics and reported reasons for motion restrictions."""

from collections import OrderedDict

RECENT_SECONDS = 5
MAX_EVENTS = 40
DRIVE_TOPIC = "/cart/status"


class CartReports:
    def __init__(self):
        self.events = OrderedDict()
        self.diagnostics = OrderedDict()
        self.drive = None
        self.safety = OrderedDict()

    @staticmethod
    def record(records, key, label, detail, level, now):
        records[key] = {"label": label[:120], "detail": detail[:420], "level": level, "at": now}
        records.move_to_end(key)
        if len(records) > MAX_EVENTS:
            records.popitem(last=False)

    def receive_diagnostics(self, message, now):
        for diagnostic in message.status:
            key = (diagnostic.hardware_id, diagnostic.name)
            level = diagnostic.level
            if isinstance(level, bytes):
                level = int.from_bytes(level, "little")
            if level == 0:
                self.diagnostics.pop(key, None)
            elif level in (1, 2, 3):
                self.record(self.diagnostics, key, diagnostic.name or "ROS diagnostics",
                            diagnostic.message, "warn" if level == 1 else "error", now)

    def receive_log(self, message, now):
        source = message.name.rsplit(".", 1)[-1].rsplit("/", 1)[-1]
        detail = message.msg
        motion = None
        if source == "collision_monitor":
            if detail.startswith("Robot to stop due to invalid source"):
                motion = "Collision monitor requested a stop: input data unavailable"
            elif detail.startswith("Robot to stop due to ") and detail.endswith(" polygon"):
                motion = "Collision monitor requested a stop: safety zone triggered"
            elif detail.startswith("Robot to "):
                self.safety.pop(source, None)
        elif source == "speed_zones" and detail.startswith("STOP: "):
            motion = "Speed zones reported a directional restriction"
        if motion:
            self.safety[source] = (now, motion, detail)
        if motion or message.level >= 30:
            self.record(self.events, (source, detail[:420]), source or "/rosout", detail,
                        "error" if message.level >= 40 else "warn", now)

    def receive_drive(self, frame, now):
        state = frame.get("drive_state") if isinstance(frame, dict) else None
        self.drive = (state, now) if type(state) is int and state in (0, 1, 2, 3) else None

    def snapshot(self, *, now, velocity, stopped, health, map_status, pose_status, odom_status, battery, nav,
                 include_recent=True):
        active = [item for item in reversed(self.diagnostics.values()) if now - item["at"] <= 10]
        for rows in (health["buttons"], health["sensors"]):
            active.extend(row for row in rows if row["level"] == "error" or row["status"] == "Not configured")
        if health["error"]:
            active.append({"label": "Device monitor", "level": "error", "detail": health["error"]})
        if not map_status.startswith("Map loaded"):
            active.append({"label": "Map", "level": "warn", "detail": map_status})
        if pose_status != "Live map pose":
            active.append({"label": "Cart position", "level": "warn", "detail": pose_status})
        if velocity is None:
            active.append({"label": "Wheel odometry", "level": "warn", "detail": odom_status})
        if not battery or battery["stale"]:
            active.append({"label": "Battery telemetry", "level": "warn",
                           "detail": "No recent battery sample"})

        motion = "Motion unavailable" if velocity is None else "Stopped" if stopped else (
            "Checking if stopped" if nearly_still(velocity) else "Moving")
        reason, detail, source = "Cause unknown", "", ""
        for button in health["buttons"]:
            if button.get("button") == "estop" and button["status"] == "Active":
                reason, detail, source = ("E-stop circuit active",
                                          "Controller feedback indicates an open E-stop circuit.",
                                          button.get("topic", DRIVE_TOPIC))
                break
        else:
            drive = self.drive[0] if self.drive and now - self.drive[1] <= 2 else None
            if drive in (0, 2, 3):
                reason = {0: "Drive disabled", 2: "E-stop latched", 3: "Emergency braking"}[drive]
                if drive == 2:   # the button is out (checked above); the Arduino stays locked until it is re-enabled
                    reason = "E-stop released, motors still locked"
                    detail = "The controller unlocks on the next Start exploration (or an enable command)."
                source = DRIVE_TOPIC
            elif motion != "Moving":
                recent = max(self.safety.items(), key=lambda item: item[1][0], default=None)
                if recent and now - recent[1][0] <= RECENT_SECONDS:
                    source, (_, reason, detail) = recent
                elif nav and nav.get("transition_at") and now - nav["transition_at"] <= RECENT_SECONDS:
                    reason = f"Navigation reported: {nav['label']}"
                    source = nav["topic"]
                    detail = "Navigation outcome is separate from measured motion."
        if reason == "Cause unknown":
            if velocity is None:
                detail = "No fresh wheel odometry to verify whether the cart stopped."
            elif motion == "Moving":
                reason = "No stop reported"
            elif stopped:
                detail = "Wheel odometry is near zero. No controller reported a cause."

        report = {
            "stop": {"motion": motion, "reason": reason, "source": source, "detail": detail},
            "active": active,
        }
        if include_recent:
            report["recent"] = [event for event in reversed(self.events.values()) if now - event["at"] <= 300]
        return report


def nearly_still(velocity):
    return velocity["speed"] < 0.015 and abs(velocity["w"]) < 0.04
