#!/usr/bin/env python3
"""Record which directions each corner lidar is blocked by the cart itself, and write ros/config/lidar_masks.yaml.

Run with the area around the cart CLEAR (1 m+), lidars running. Records SECONDS of /scan_<corner> (raw driver output),
and marks every direction where the lidar sees something closer than NEAR m in at least SHARE of the scans: the cart's
own frame, wheels, casters, brackets and shields. Neighbouring blocked directions become sectors (padded by PAD deg),
each with a cut-off range = the farthest blocked reading there + MARGIN. ros/scan_filter.py then drops readings in a
sector that are closer than its cut-off (things farther away in that direction are still seen).

Run:  source /opt/ros/jazzy/setup.bash && python3 ~/Auto_Cart/tools/make_lidar_masks.py [seconds]
Then restart scan_filter.py (it reads the file at start).
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

CORNERS = ["front_left", "front_right", "rear_left", "rear_right"]
NEAR = 0.6       # m: closer than this, in the clear-area recording, counts as the cart itself
SHARE = 0.6      # blocked in at least this share of scans
PAD = 2.0        # deg added on each side of a sector
MARGIN = 0.05    # m added to the cut-off range
BIN = 1.0        # deg per bin
SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0
OUT = Path(__file__).resolve().parent.parent / "ros/config/lidar_masks.yaml"

nb = int(360 / BIN)


class Rec(Node):
    def __init__(self):
        super().__init__("make_lidar_masks")
        self.n = {c: 0 for c in CORNERS}
        self.hits = {c: np.zeros(nb) for c in CORNERS}
        self.far = {c: np.zeros(nb) for c in CORNERS}
        for c in CORNERS:
            self.create_subscription(LaserScan, f"scan_{c}", lambda m, c=c: self.on(c, m), qos_profile_sensor_data)

    def on(self, c, m):
        r = np.asarray(m.ranges, dtype=float)
        a = np.degrees(m.angle_min + m.angle_increment * np.arange(len(r)))
        b = (np.floor(np.mod(a, 360) / BIN).astype(int)) % nb
        near = np.isfinite(r) & (r > 0.01) & (r < NEAR)
        seen = np.zeros(nb, bool)
        seen[b[near]] = True
        self.hits[c] += seen
        np.maximum.at(self.far[c], b[near], r[near])
        self.n[c] += 1


def sectors(hits, far, n):
    blocked = hits >= SHARE * n
    out = []
    i = 0
    while i < nb:
        if not blocked[i]:
            i += 1
            continue
        j = i
        while j + 1 < nb and blocked[j + 1]:
            j += 1
        out.append([round(i * BIN - PAD, 1), round((j + 1) * BIN + PAD, 1), round(float(far[i:j + 1].max()) + MARGIN, 3)])
        i = j + 1
    # a sector touching 0 deg and one touching 360 deg stay separate; scan_filter checks angles +-360 too
    return out


def main():
    rclpy.init()
    node = Rec()
    end = time.time() + SECONDS
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    lines = ["# Directions each corner lidar sees the cart itself (tools/make_lidar_masks.py, area clear).",
             "# corner: list of [from_deg, to_deg, cut_off_m] in the lidar's own scan angles; readings in the sector",
             "# closer than cut_off are dropped by ros/scan_filter.py.",
             f"# recorded {time.strftime('%Y-%m-%d %H:%M')}, {SECONDS:.0f} s"]
    for c in CORNERS:
        if node.n[c] == 0:
            print(f"{c}: NO SCANS - not written")
            lines.append(f"{c}: []   # no scans received")
            continue
        s = sectors(node.hits[c], node.far[c], node.n[c])
        print(f"{c}: {node.n[c]} scans, {len(s)} sectors: {s}")
        lines.append(f"{c}: {s}")
    OUT.write_text("\n".join(lines) + "\n")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
