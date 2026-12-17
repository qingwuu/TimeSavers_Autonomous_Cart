#!/usr/bin/env python3
"""Measure the real D455's mounting angle and height from the floor, and (with --write) save them to
ros/config/camera_mount_real.yaml for ros/launch/sensors.launch.py.

How: collect a few depth clouds, fit the floor plane (RANSAC) in the camera's optical frame (X right, Y down,
Z forward). The plane's normal gives the camera's pitch (nose down) and roll; its distance gives the height above
the floor. The floor is z = -WHEEL_RADIUS in base_link (base_link is at the wheel axles), so camera z = height -
WHEEL_RADIUS. x, y, yaw are kept from the yaml (the floor cannot tell them).

Needs: the camera stack running (explore_real.launch.py or just the D455 node), the cart on level floor, and
about 1-3 m of clear, flat floor in front of the camera. Nothing moves.

Run:  source /opt/ros/jazzy/setup.bash && python3 ~/Auto_Cart/tools/calibrate_camera.py          (measure only)
      ... calibrate_camera.py --write                                                         (also save)
Then restart sensors.launch.py (or the whole stack) so the new frame is used.
"""
import argparse
import math
import time
from pathlib import Path

import numpy as np
import yaml

MOUNT_FILE = Path(__file__).resolve().parent.parent / "ros/config/camera_mount_real.yaml"
TOPIC = "/camera/depth/color/points"
WHEEL_RADIUS = 0.0762
NEAR, FAR = 0.6, 3.5        # m along the lens axis: floor points used
CLOUDS = 10
RANSAC_TRIES = 300
INLIER = 0.02               # m


def fit_floor(p, rng):
    """RANSAC plane n.p + d = 0 with |n| = 1 and d > 0 (camera above it). Returns n, d, inlier fraction."""
    best = (None, None, 0)
    for _ in range(RANSAC_TRIES):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        d = -n @ a
        count = np.sum(np.abs(p @ n + d) < INLIER)
        if count > best[2]:
            best = (n, d, count)
    n, d, _ = best
    inl = p[np.abs(p @ n + d) < INLIER]
    # refine: least squares on the inliers
    c = inl.mean(axis=0)
    n = np.linalg.svd(inl - c, full_matrices=False)[2][-1]
    d = -n @ c
    if d < 0:
        n, d = -n, -d
    frac = np.mean(np.abs(p @ n + d) < INLIER)
    return n, d, frac


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true", help="save the result to camera_mount_real.yaml")
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2

    rclpy.init()
    node = Node("calibrate_camera")
    clouds = []

    def on_cloud(msg):
        if len(clouds) < CLOUDS:
            xyz = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
            clouds.append(np.asarray(xyz, dtype=float).reshape(-1, 3))

    node.create_subscription(PointCloud2, TOPIC, on_cloud, qos_profile_sensor_data)
    t0 = time.time()
    while len(clouds) < CLOUDS and time.time() - t0 < 15:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if not clouds:
        raise SystemExit(f"no clouds on {TOPIC} in 15 s: is the camera running?")

    p = np.vstack(clouds)
    p = p[(p[:, 2] > NEAR) & (p[:, 2] < FAR) & (p[:, 1] > 0.0)]   # ahead, below the lens axis (Y is down)
    if len(p) > 60000:
        p = p[np.random.default_rng(0).choice(len(p), 60000, replace=False)]
    if len(p) < 500:
        raise SystemExit(f"only {len(p)} points ahead and below the camera: is there floor in view?")
    n, d, frac = fit_floor(p, np.random.default_rng(1))
    down = -n                                   # unit vector toward the floor, in the optical frame
    pitch = math.asin(np.clip(down[2], -1, 1))  # lens axis (Z) tilted toward the floor = nose down (+pitch)
    roll = math.asin(np.clip(down[0], -1, 1))   # camera right (X) tilted toward the floor = +roll (right side down)
    height = float(d)

    m = yaml.safe_load(MOUNT_FILE.read_text())
    new = dict(m, pitch=round(pitch, 4), roll=round(roll, 4), z=round(height - WHEEL_RADIUS, 4))
    print(f"floor fit: {frac * 100:.0f}% of {len(p)} points within {INLIER * 100:.0f} cm of the plane")
    print(f"  pitch {math.degrees(pitch):6.2f} deg down   (file: {math.degrees(m['pitch']):.2f})")
    print(f"  roll  {math.degrees(roll):6.2f} deg          (file: {math.degrees(m['roll']):.2f})")
    print(f"  height above floor {height:.3f} m -> base_link z {new['z']:.3f}   (file: {m['z']:.3f})")
    if frac < 0.5:
        print("WARNING: under half the points fit one plane: clear the floor in front and run again")
    if args.write:
        lines = [l for l in MOUNT_FILE.read_text().splitlines() if l.startswith("#")]
        lines.append(f"# Last measured {time.strftime('%Y-%m-%d %H:%M')} ({frac * 100:.0f}% floor fit).")
        lines += [f"{k}: {new[k]}" for k in ("x", "y", "z", "roll", "pitch", "yaw")]
        MOUNT_FILE.write_text("\n".join(lines) + "\n")
        print(f"saved to {MOUNT_FILE}")


if __name__ == "__main__":
    main()
