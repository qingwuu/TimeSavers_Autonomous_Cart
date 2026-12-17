#!/usr/bin/env python3
"""Real cart base driver: Arduino (firmware/cart_drive) <-> ROS 2.

  in : /cmd_vel_safe (geometry_msgs/Twist; the safety chain's output, same topic Isaac used)
  out: /odom (nav_msgs/Odometry), TF odom -> base_link, /joint_states (wheel angles)

Every 50 ms it sends "V <l> <r>" (wheel speed in encoder counts/s), which also feeds the Arduino watchdog.
If no cmd_vel arrives for cmd_timeout seconds it sends V 0 0. On exit it sends D (disable).
It never re-enables after an e-stop (firmware state 2) by itself: a person publishes /cart_enable.
After a watchdog stop (state 0) it re-enables only when a new non-zero cmd_vel arrives.

Heading: wheels slip on spins (2026-12-07 the cart spun into a wall while odom thought it had not turned), so
when /imu/data is fresh the yaw step comes from the IMU gyro, the wheels give only the distance. The vertical
axis is found from gravity (any mounting works if the IMU is fixed firmly); the gyro bias is learned while the
wheels stand still. use_imu_yaw:=false, or no IMU data for imu_timeout s, goes back to wheel-only heading.

SAFETY: opening the port must not reset the Arduino with motor power on (the pins float during boot).
This node clears HUPCL and keeps DTR as it is, so it does not reset a board whose port was already opened
once with -hupcl (stty -F /dev/cart_arduino -hupcl). Stop any other program holding the port first.
The very first open after plugging the Arduino in DOES reset it: do that with the motor power unplugged.

Run:  source /opt/ros/jazzy/setup.bash && python3 ~/Auto_Cart/ros/cart_base.py
"""
import glob, json, math, termios, threading, time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Empty, String
from tf2_ros import TransformBroadcaster

COUNTS_PER_TURN = 13824.0


def find_port():
    for p in ('/dev/cart_arduino',
              '/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_24230303637351F04132-if00'):
        if glob.glob(p):
            return p
    hits = glob.glob('/dev/serial/by-id/*24230303637351F04132*')
    if hits:
        return hits[0]
    raise RuntimeError('Arduino not found (serial 24230303637351F04132)')


class CartBase(Node):
    def __init__(self):
        super().__init__('cart_base')
        p = self.declare_parameter
        self.port = p('port', '').value or find_port()
        self.r = p('wheel_radius', 0.0762).value
        self.track = p('wheel_separation', 0.6773).value
        self.max_v = p('max_speed', 0.3).value          # m/s, per wheel, first runs: keep it low
        self.cap = int(p('pwm_cap', 80).value)
        self.kp = p('kp', 0.003).value
        self.ki = p('ki', 0.05).value
        self.cmd_timeout = p('cmd_timeout', 0.5).value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.publish_tf = p('publish_tf', True).value
        self.home_button_pin = p('home_button_pin', 0).value  # Set to 12 or 13 only after identifying the switch.
        self.m_per_count = 2 * math.pi * self.r / COUNTS_PER_TURN
        self.use_imu = p('use_imu_yaw', True).value
        self.imu_timeout = p('imu_timeout', 0.3).value
        self.up = None                  # unit vector of 'up' in the IMU frame (from gravity)
        self.bias = 0.0                 # gyro rate about 'up' while standing still
        self.bias_n = 0
        self.imu_yaw = 0.0              # integrated IMU heading (rad, not wrapped)
        self.imu_rate = 0.0
        self.imu_used = None            # imu_yaw at the last odometry step
        self.imu_t = None               # last IMU stamp (s)
        self.imu_seen = -1e9            # monotonic time of the last IMU message
        self.still = True               # wheels standing still (from the last Arduino status)
        self.yaw_src = 'wheels'
        # Encoder guard: motors pushing hard while the encoders count nothing = encoder fault or a stall.
        # The PI then winds up to the cap (2026-12-07: a 0.3 rad/s turn became a very fast spin). Disable and latch
        # until a person publishes /cart_enable.
        self.stall_pwm = p('stall_pwm', 50).value
        self.stall_s = p('stall_s', 0.6).value
        self.stall_since = None
        self.enc_fault = False
        self.status_log = p('status_log', '').value
        self.status_f = open(self.status_log, 'a', buffering=1) if self.status_log else None

        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = self.port, 115200, 0.05
        self.ser.dtr = True            # Linux default when opening: no edge, so no reset if already high
        self.ser.open()
        attrs = termios.tcgetattr(self.ser.fd)
        attrs[2] &= ~termios.HUPCL     # keep DTR up when we close, so the next open does not reset
        termios.tcsetattr(self.ser.fd, termios.TCSANOW, attrs)
        self.lock = threading.Lock()

        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.fw_state = None
        self.last_enc = None
        self.x = self.y = self.th = 0.0
        self.wheel_ang = [0.0, 0.0]
        self.last_err = ''
        self.hold = False

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.status_pub = self.create_publisher(String, '/cart/status', 1)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel_safe', self.on_cmd, 10)
        if self.use_imu:
            from rclpy.qos import qos_profile_sensor_data
            self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data)
        # A person unlocks after an e-stop:  ros2 topic pub --once /cart_enable std_msgs/msg/Empty
        # (the Arduino refuses it while an e-stop is still pressed)
        self.create_subscription(Empty, 'cart_enable', self.on_enable, 1)
        # Stop button (ros/explore_ctl.py): disable the motors now. Not a latch: a new non-zero cmd_vel re-enables.
        self.create_subscription(Empty, 'cart_disable', lambda _: self.send('D'), 1)
        # Watchdog pause (ros/explore_guard.py): while /cart_hold is true the motors stay disabled and cmd_vel is
        # ignored (no automatic re-enable); when it goes false, the next non-zero cmd_vel re-enables as usual.
        from rclpy.qos import DurabilityPolicy, QoSProfile
        self.create_subscription(Bool, 'cart_hold', self.on_hold,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # Settle first: right after the port opens, the first line sent got garbled ("ERR long" / "ERR cmd",
        # 2026-12-06) and the Arduino was left without gains. Wait, drop any half line, then send the settings.
        # read_loop re-sends them if the Arduino ever answers "ERR no gains" (e.g. after a reset).
        time.sleep(0.5)
        self.ser.reset_input_buffer()
        self.send('')
        self.send_settings()
        self.create_timer(0.05, self.tick)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.get_logger().info(f'cart_base on {self.port}: max {self.max_v} m/s, cap {self.cap}')

    def send_settings(self):
        for line in (f'K {self.kp} {self.ki}', f'C {self.cap}', 'W 300'):
            self.send(line)

    def send(self, line):
        with self.lock:
            self.ser.write((line + '\n').encode())

    def on_hold(self, msg):
        if msg.data != self.hold:
            self.get_logger().info('HOLD: motors disabled by the watchdog' if msg.data else 'hold released')
        self.hold = msg.data
        if self.hold:
            self.send('D')

    def on_enable(self, _):
        if self.enc_fault:
            self.get_logger().info('encoder fault latch cleared by /cart_enable')
        self.enc_fault = False
        self.stall_since = None
        self.send('E')

    def on_imu(self, m):
        a = m.linear_acceleration
        n = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        if 7.0 < n < 12.5:              # near 1 g: update 'up' slowly (ignores bumps and turns)
            # The TM151 reports the gravity vector (it points DOWN), not the usual upward reaction: up = -a.
            # Checked 2026-12-07: a left turn by hand gave gyro x +41 deg with accel x -9.5 (wheels: +40.6 deg).
            u = (-a.x / n, -a.y / n, -a.z / n)
            if self.up is None:
                self.up = u
                self.get_logger().info(f'IMU up axis in imu frame: ({u[0]:.2f}, {u[1]:.2f}, {u[2]:.2f})')
            else:
                k = 0.01
                v = [self.up[i] * (1 - k) + u[i] * k for i in range(3)]
                vn = math.sqrt(sum(x * x for x in v))
                self.up = tuple(x / vn for x in v)
        if self.up is None:
            return
        g = m.angular_velocity
        rate = g.x * self.up[0] + g.y * self.up[1] + g.z * self.up[2]
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.imu_t is None else t - self.imu_t
        self.imu_t = t
        if self.still and abs(rate) < 0.05:     # learn the bias while the wheels stand still
            self.bias_n += 1
            k = max(0.005, 1.0 / self.bias_n)
            self.bias += (rate - self.bias) * k
        if self.bias_n < 20:                    # not enough still samples yet: wheels decide
            return
        self.imu_rate = rate - self.bias
        if 0.0 < dt < 0.2:
            self.imu_yaw += self.imu_rate * dt
        self.imu_seen = time.monotonic()

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_time = time.monotonic()

    def tick(self):
        v, w = self.cmd
        if time.monotonic() - self.cmd_time > self.cmd_timeout:
            v = w = 0.0
        vl = v - w * self.track / 2
        vr = v + w * self.track / 2
        k = max(abs(vl), abs(vr)) / self.max_v
        if k > 1:
            vl, vr = vl / k, vr / k
        moving = abs(vl) > 1e-3 or abs(vr) > 1e-3
        if self.hold:
            if self.fw_state == 1:
                self.send('D')
            return
        if self.enc_fault:
            if self.fw_state == 1:
                self.send('D')
            return
        if self.fw_state == 0 and moving:
            self.send('E')                       # enable (after start or a watchdog stop), never after e-stop
        if self.fw_state == 1:
            cl, cr = (round(x / self.m_per_count) for x in (vl, vr))
            self.send(f'V {cl} {cr}')

    def read_loop(self):
        buf = b''
        while rclpy.ok():
            try:
                buf += self.ser.read(256)
            except serial.SerialException as e:
                self.get_logger().error(f'serial: {e}')
                return
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                line = raw.decode(errors='replace').strip()
                if line.startswith('S '):
                    self.on_status(line)
                elif line.startswith('ERR') and line != self.last_err:
                    self.last_err = line
                    if 'no gains' in line:
                        self.send_settings()
                    self.get_logger().warn(f'arduino: {line}')
                elif line and not line.startswith('OK V'):
                    self.get_logger().info(f'arduino: {line}')

    def on_status(self, line):
        f = line.split()
        if len(f) < 10:
            return
        try:
            state, encl, encr, vell, velr = int(f[2]), int(f[6]), int(f[7]), float(f[8]), float(f[9])
        except ValueError:
            return
        if state != self.fw_state:
            names = {0: 'disabled', 1: 'enabled', 2: 'E-STOP latched (release it, then send E by hand)', 3: 'E-STOP braking'}
            self.get_logger().info(f'arduino state: {names.get(state, state)}')
            self.fw_state = state
        self.publish_status(state, f[10:13])
        if self.status_f:
            self.status_f.write(f'{time.time():.3f} {line}\n')
        try:
            pwm = max(abs(int(f[4])), abs(int(f[5])))
        except ValueError:
            pwm = 0
        if state == 1 and pwm >= self.stall_pwm and self.last_enc is not None and (encl, encr) == self.last_enc:
            now = time.monotonic()
            if self.stall_since is None:
                self.stall_since = now
            elif now - self.stall_since > self.stall_s and not self.enc_fault:
                self.enc_fault = True
                self.send('D')
                self.get_logger().error(f'ENCODER FAULT or stall: PWM {pwm} for {self.stall_s} s with no encoder '
                                        f'counts. Motors disabled until /cart_enable. Status: {line}')
        elif (encl, encr) != self.last_enc:
            self.stall_since = None
        if self.last_enc is None:
            self.last_enc = (encl, encr)
            return
        dl = (encl - self.last_enc[0]) * self.m_per_count
        dr = (encr - self.last_enc[1]) * self.m_per_count
        self.last_enc = (encl, encr)
        if abs(dl) > 0.5 or abs(dr) > 0.5:      # Arduino reset (counts jumped): skip this step
            return
        ds, dth = (dl + dr) / 2, (dr - dl) / self.track
        self.still = abs(vell) < 1 and abs(velr) < 1 and dl == 0 and dr == 0
        imu_ok = self.use_imu and time.monotonic() - self.imu_seen < self.imu_timeout
        yaw = self.imu_yaw
        if imu_ok and self.imu_used is not None:
            dth = yaw - self.imu_used
        self.imu_used = yaw if imu_ok else None
        src = 'imu' if imu_ok else 'wheels'
        if src != self.yaw_src:
            self.get_logger().info(f'heading from {src}')
            self.yaw_src = src
        self.x += ds * math.cos(self.th + dth / 2)
        self.y += ds * math.sin(self.th + dth / 2)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        self.wheel_ang[0] += dl / self.r
        self.wheel_ang[1] += dr / self.r
        vl, vr = vell * self.m_per_count, velr * self.m_per_count
        w = self.imu_rate if src == 'imu' else (vr - vl) / self.track
        self.publish((vl + vr) / 2, w)

    def publish_status(self, state, inputs):
        if state not in (0, 1, 2, 3) or len(inputs) != 3 or any(value not in ('0', '1') for value in inputs):
            return
        estop, d12, d13 = (value == '1' for value in inputs)
        status = {
            'drive_state': state, 'estop_active': estop,
            'd12_pressed': d12, 'd13_pressed': d13,
        }
        if self.home_button_pin in (12, 13):
            status['home_pressed'] = d12 if self.home_button_pin == 12 else d13
        self.status_pub.publish(String(data=json.dumps(status)))

    def publish(self, v, w):
        now = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.th / 2), math.cos(self.th / 2)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, self.odom_frame, self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        for i, c in ((0, 0.01), (7, 0.01), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.05)):
            o.pose.covariance[i] = c
            o.twist.covariance[i] = c
        self.odom_pub.publish(o)
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, self.odom_frame, self.base_frame
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf.sendTransform(t)
        js = JointState()
        js.header.stamp = now
        js.name = ['wheel_left_joint', 'wheel_right_joint']
        js.position = list(self.wheel_ang)
        self.js_pub.publish(js)

    def stop(self):
        try:
            self.send('D')
        except Exception:
            pass


def main():
    rclpy.init()
    node = CartBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
