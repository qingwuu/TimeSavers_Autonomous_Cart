#!/usr/bin/env python3
"""How much load is on the cart, found from the wheels: torque vs acceleration. Then speed and acceleration limits
that fit that load.

Idea (Newton): the wheels push the cart with  F = (torque_left + torque_right) / wheel_radius.
Driving straight,  F = mass * acceleration + friction.  Many (acceleration, F) samples give a straight line:
its slope is the mass (cart + load), its offset the friction. Load = mass - the empty cart's mass.
Needs both speeding up / slowing down AND steady driving in the samples, so the two can be told apart.

  sim:       torques from Isaac's /joint_states (effort of wheel_left_joint, wheel_right_joint)
  real cart: torque = motor torque constant x motor current, read from the BLD-530S drivers (to be done)

The load can change at any stop (someone loads the cart). So after standing still STOP_RESET s the cart drives as if
fully loaded until it has measured again (a few seconds of straight driving).

Limits for the load (straight line from empty to CAPACITY):
  top speed     EMPTY_SPEED -> FULL_SPEED   published on /load_max_speed; ros/speed_zones.py takes it into /speed_limit
  acceleration  EMPTY_ACCEL -> FULL_ACCEL   set on Nav2's velocity smoother (max_accel / max_decel)
  braking       EMPTY_DECEL -> FULL_DECEL

Also writes load.csv into the newest run folder (~/Auto_Cart/runs/<date-time>/) for tools/plot_run.py.
Started by ros/launch/safety.launch.py.
"""
import glob
import math
import os
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32

SIM_TIME = "false" if __import__("os").environ.get("CART_REAL") == "1" else "true"  # real cart: CART_REAL=1

WHEELS = ["wheel_left_joint", "wheel_right_joint"]
WHEEL_RADIUS = 0.0762  # m (cart.urdf)
EMPTY_KG = 57.9        # kg the wheels "feel" with no load: 56.8 kg of parts (cart.urdf) + ~1.1 kg for the spinning
                       # wheels. Check it with an empty run: the estimate should then be near 0. (The real cart will
                       # feel more: the motors' spinning parts, geared up 27:1, act like extra mass. Measure it there.)
CAPACITY = 150.0       # kg of load the limits are planned for (full load)
EMPTY_SPEED, FULL_SPEED = 1.5, 1.0   # m/s (the wheels top out at 1.68 m/s with no load)
EMPTY_ACCEL, FULL_ACCEL = 1.0, 0.5   # m/s^2
EMPTY_DECEL, FULL_DECEL = 1.5, 0.8   # m/s^2 (a heavy load needs gentler braking: it could slide or tip)

RATE = 20.0            # Hz, samples
A_WINDOW = 0.3         # s of speed history for the acceleration
STRAIGHT = 0.15        # rad/s, turning slower than this counts as straight
A_HIGH, A_LOW = 0.25, 0.08   # m/s^2: "speeding up / slowing down" samples and "steady" samples
NEED_HIGH, NEED_LOW, NEED_ALL = 8, 8, 30
STOP_RESET = 3.0       # s standing still: the load may have changed, measure again
KEEP = 400             # most recent samples used


def lerp(a, b, f):
    return a + (b - a) * min(max(f, 0.0), 1.0)


class LoadEstimator(Node):
    def __init__(self):
        super().__init__("load_estimator")
        self.v_hist = deque()   # (t, v)
        self.f_hist = deque()   # (t, wheel force)
        self.torque = None      # latest (t, [left, right]), forward-positive once signs are known
        self.wheel_vel = None
        self.signs = None       # +1/-1 per wheel: joint direction that drives the cart forward
        self.w = 0.0
        self.samples = []       # (a, F)
        self.still_since = None
        self.payload = None     # None = not measured since the last stop: drive as if full
        self.limits = None
        self.csv = None
        self.csv_dir = None
        self.flip = 1.0
        self.lim = None
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.pub_load = self.create_publisher(Float32, "cart_load", 1)
        self.pub_speed = self.create_publisher(Float32, "load_max_speed", 1)
        self.smoother = self.create_client(SetParameters, "/velocity_smoother/set_parameters")
        self.create_timer(1.0 / RATE, self.tick)
        self.create_timer(0.5, self.publish)
        self.apply()

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_joints(self, msg):
        if not msg.effort or not msg.velocity:
            return
        try:
            idx = [list(msg.name).index(n) for n in WHEELS]
        except ValueError:
            return
        self.wheel_vel = [msg.velocity[i] for i in idx]
        self.torque = [msg.effort[i] for i in idx]
        if self.signs is not None:
            t = self.now()
            self.f_hist.append((t, sum(s * tq for s, tq in zip(self.signs, self.torque)) / WHEEL_RADIUS))
            while self.f_hist and t - self.f_hist[0][0] > A_WINDOW:
                self.f_hist.popleft()

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.v_hist.append((t, msg.twist.twist.linear.x))
        self.w = msg.twist.twist.angular.z
        while self.v_hist and t - self.v_hist[0][0] > A_WINDOW:
            self.v_hist.popleft()

    def accel(self):
        """Over the last A_WINDOW s: speed gained / time, and the mean wheel force. (Their ratio is exact even while
        the acceleration changes: the push over a time = mass x speed gained.)"""
        if len(self.v_hist) < 4 or len(self.f_hist) < 4:
            return None, None
        t, v = np.array(self.v_hist).T
        if t[-1] - t[0] < A_WINDOW * 0.6:
            return None, None
        return float((v[-1] - v[0]) / (t[-1] - t[0])), float(np.mean([f for _, f in self.f_hist]))

    def tick(self):
        if not self.v_hist or self.torque is None:
            return
        v = self.v_hist[-1][1]
        now = self.now()
        # stopped long enough for someone to load the cart: measure again
        if abs(v) < 0.02:
            self.still_since = self.still_since or now
            if now - self.still_since > STOP_RESET and (self.samples or self.payload is not None):
                self.samples = []
                if self.payload is not None:
                    self.get_logger().info(f"stopped {STOP_RESET:.0f} s: the load may change; drive as if full "
                                           f"until measured again")
                self.payload = None
                self.apply()
        else:
            self.still_since = None
        # which way each wheel joint turns when the cart goes forward (learnt once, at a clear forward speed)
        if self.signs is None and v > 0.3 and abs(self.w) < STRAIGHT and self.wheel_vel:
            self.signs = [1.0 if wv > 0 else -1.0 for wv in self.wheel_vel]
        a, force = self.accel()
        if self.signs is None or a is None or abs(self.w) > STRAIGHT or abs(v) < 0.05 or abs(a) > 3.0:
            return
        self.samples = (self.samples + [(a, force)])[-KEEP:]
        self.fit()

    def fit(self):
        s = np.array(self.samples)
        high, low = np.sum(np.abs(s[:, 0]) > A_HIGH), np.sum(np.abs(s[:, 0]) < A_LOW)
        if len(s) < NEED_ALL or high < NEED_HIGH or low < NEED_LOW:
            return
        m, b = np.polyfit(s[:, 0], self.flip * s[:, 1], 1)
        if m < 0:
            # Isaac may report the joint's reaction torque (opposite sign): then the slope comes out negative
            self.flip = -self.flip
            self.get_logger().warn("wheel torques come with the opposite sign; flipping them")
            m, b = -m, -b
        payload = float(np.clip(m - EMPTY_KG, 0.0, 2 * CAPACITY))
        if self.payload is not None and abs(payload - self.payload) <= 10:
            return  # about the same: keep the limits steady
        if True:
            scatter = float(np.std(self.flip * s[:, 1] - (m * s[:, 0] + b)))
            self.get_logger().info(f"load measured: {payload:.0f} kg (cart + load {m:.0f} kg, friction {b:.0f} N, "
                                   f"{len(s)} samples, scatter {scatter:.0f} N)")
        self.payload = payload
        self.apply()

    def apply(self):
        """Limits for the measured load (or full load while unknown); tell the velocity smoother when they change."""
        f = (self.payload if self.payload is not None else CAPACITY) / CAPACITY
        lim = (lerp(EMPTY_SPEED, FULL_SPEED, f), lerp(EMPTY_ACCEL, FULL_ACCEL, f), lerp(EMPTY_DECEL, FULL_DECEL, f))
        if self.limits is None or max(abs(x - y) for x, y in zip(lim, self.limits)) > 0.05:
            if self.set_smoother(lim[1], lim[2]):
                self.limits = lim
                self.get_logger().info(
                    f"limits for {'unknown (as if full)' if self.payload is None else f'{self.payload:.0f} kg'} load: "
                    f"top speed {lim[0]:.1f} m/s, accel {lim[1]:.1f}, braking {lim[2]:.1f} m/s^2")
        self.lim = lim

    def publish(self):
        """2 Hz: the load and top speed on their topics, a load.csv row."""
        if self.lim is None:
            return
        self.pub_load.publish(Float32(data=float(self.payload if self.payload is not None else -1.0)))
        self.pub_speed.publish(Float32(data=float(self.lim[0])))
        self.log_row(self.lim)
        if self.limits is None or self.limits != self.lim:
            self.apply()  # the smoother was not up yet: try again

    def set_smoother(self, acc, dec):
        if not self.smoother.service_is_ready():
            return False  # Nav2 not up yet: publish() tries again (until then it uses nav2.yaml's values)
        req = SetParameters.Request()
        # y must be non-zero: the smoother refuses 0 for any axis when set while running (y is unused here)
        for name, vals in (("max_accel", [acc, 0.01, 1.2]), ("max_decel", [-dec, -0.01, -1.2])):
            req.parameters.append(Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=[float(x) for x in vals])))
        fut = self.smoother.call_async(req)
        fut.add_done_callback(lambda f: [self.get_logger().warn(f"velocity smoother refused: {r.reason}")
                                         for r in (f.result().results if f.result() else []) if not r.successful])
        return True

    def log_row(self, lim):
        runs = sorted(glob.glob(os.path.expanduser("~/Auto_Cart/runs/*/")))
        if not runs:
            return
        if runs[-1] != self.csv_dir:
            if self.csv:
                self.csv.close()
            self.csv_dir = runs[-1]
            new = not os.path.exists(os.path.join(self.csv_dir, "load.csv"))
            self.csv = open(os.path.join(self.csv_dir, "load.csv"), "a")
            if new:
                self.csv.write("t,payload_est,max_speed,accel,decel,samples\n")
        est = self.payload if self.payload is not None else float("nan")
        self.csv.write(f"{self.now():.2f},{est:.1f},{lim[0]:.2f},{lim[1]:.2f},{lim[2]:.2f},{len(self.samples)}\n")
        self.csv.flush()


def main():
    rclpy.init(args=["--ros-args", "-p", f"use_sim_time:={SIM_TIME}"])
    try:
        rclpy.spin(LoadEstimator())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
