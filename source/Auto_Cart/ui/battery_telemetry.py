"""Receive normalized battery samples through stdin and atomically write the latest one."""

import argparse
import json
import math
import os
import sys
import tempfile
import time
from pathlib import Path

FIELDS = ("voltage_v", "current_a", "power_w", "soc_pct", "temperature_c",
          "remaining_ah", "full_capacity_ah", "min_cell_v", "max_cell_v")


def number(value):
    if type(value) in (int, float):
        try:
            return float(value) if math.isfinite(value) else None
        except OverflowError:
            return None
    return None


def normalize(sample):
    if not isinstance(sample, dict):
        raise ValueError("Expected one JSON object per line")
    source = sample.get("source")
    if not isinstance(source, str) or not source.strip() or len(source) > 100:
        raise ValueError("source must be a short description of the data source")
    stamp = number(sample.get("observed_at"))
    if stamp is None or stamp <= 0 or stamp > time.time() + 2:
        raise ValueError("observed_at must be the actual sample time in Unix seconds")
    values = {field: number(sample.get(field)) for field in FIELDS}
    if values["soc_pct"] is not None and not 0 <= values["soc_pct"] <= 100:
        raise ValueError("soc_pct must be in 0–100")
    if values["power_w"] is None and values["voltage_v"] is not None and values["current_a"] is not None:
        values["power_w"] = number(values["voltage_v"] * values["current_a"])
    for key in ("health", "status"):
        value = sample.get(key)
        values[key] = value[:100] if isinstance(value, str) else None
    return {**values, "source": source.strip(), "observed_at": stamp,
            "manual": sample.get("manual") is True}


def from_ros_battery(message, source="ROS BatteryState"):
    if not message.present:
        return None
    stamp = message.header.stamp
    cells = [v for v in message.cell_voltage if math.isfinite(v)]
    soc = number(message.percentage)
    return normalize({
        "source": source, "observed_at": stamp.sec + stamp.nanosec / 1e9 or time.time(),
        "voltage_v": message.voltage, "current_a": message.current,
        "temperature_c": message.temperature, "remaining_ah": message.charge,
        "full_capacity_ah": message.capacity,
        "soc_pct": soc * 100 if soc is not None else None,
        "min_cell_v": min(cells, default=None), "max_cell_v": max(cells, default=None),
        "status": {1: "Charging", 2: "Discharging", 3: "Not charging", 4: "Full"}.get(
            message.power_supply_status),
        "health": {1: "Good", 2: "Overheat", 3: "Dead", 4: "Overvoltage", 5: "Failure",
                   6: "Cold", 7: "Watchdog expired", 8: "Safety timer expired"}.get(
            message.power_supply_health),
    })


def write_sample(path, sample):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as stream:
        pending = Path(stream.name)
        try:
            json.dump(sample, stream, allow_nan=False)
            stream.close()
            os.replace(pending, path)
        finally:
            if pending.exists():
                pending.unlink()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--manual", action="store_true", help="mark a manually transcribed sample")
    args = parser.parse_args()
    failed = False
    for line in sys.stdin:
        try:
            sample = json.loads(line)
            if args.manual and isinstance(sample, dict):
                sample.setdefault("observed_at", time.time())
                sample["manual"] = True
            write_sample(args.output, normalize(sample))
        except (ValueError, OSError) as exc:
            print(f"Battery sample rejected: {exc}", file=sys.stderr)
            failed = True
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
