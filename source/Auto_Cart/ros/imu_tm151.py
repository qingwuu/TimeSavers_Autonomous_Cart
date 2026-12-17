#!/usr/bin/env python3
"""TM151 IMU -> ROS 2 sensor_msgs/Imu on /imu/data (frame imu_link). Listen-only, never writes to the IMU.

Decoding is the same as tools/imu_tm151_read.py (EasyProfile: AA 55 | len | payload | 2-byte checksum).
Orientation comes from the IMU's own roll/pitch/yaw (degrees), gyro in rad/s, accel in g (converted to m/s^2).
The IMU is not mounted yet: until it is fixed to the frame with its axes matching imu_link, use it for
nothing but checking. Yaw is magnetometer-based, so near motors and steel trust it little (big yaw covariance).

Run:  source /opt/ros/jazzy/setup.bash && python3 ~/Auto_Cart/ros/imu_tm151.py
"""
import glob, math, struct

import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import Imu

G = 9.80665


def quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class ImuNode(Node):
    def __init__(self):
        super().__init__('imu_tm151')
        port = self.declare_parameter('port', '').value or (
            glob.glob('/dev/cart_imu') + glob.glob('/dev/serial/by-id/*STM32_Virtual_ComPort*'))[0]
        self.frame = self.declare_parameter('frame_id', 'imu_link').value
        self.ser = serial.Serial(port, 115200, timeout=0)
        self.pub = self.create_publisher(Imu, 'imu/data', 20)
        self.buf = b''
        self.rpy = self.gyro = self.acc = None
        self.create_timer(0.005, self.poll)
        self.get_logger().info(f'TM151 on {port} -> /imu/data ({self.frame})')

    def poll(self):
        self.buf += self.ser.read(4096)
        while True:
            i = self.buf.find(b'\xaa\x55')
            if i < 0 or len(self.buf) < i + 3:
                self.buf = self.buf[i:] if i >= 0 else self.buf[-1:]
                return
            n = self.buf[i + 2]
            end = i + 3 + n + 2
            if len(self.buf) < end:
                self.buf = self.buf[i:]
                return
            p = self.buf[i + 3:i + 3 + n]
            self.buf = self.buf[end:]
            if n < 8:
                continue
            typ, data = p[0], p[8:]
            if typ == 0x23 and len(data) >= 12:
                self.rpy = [math.radians(a) for a in struct.unpack_from('<3f', data)]
            elif typ == 0x29 and len(data) >= 36:
                v = struct.unpack_from('<9f', data)
                self.gyro, self.acc = v[0:3], [a * G for a in v[3:6]]
                self.publish()          # one message per gyro/accel frame (~50 Hz)

    def publish(self):
        if self.rpy is None:
            return
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame
        q = quat(*self.rpy)
        m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = q
        m.orientation_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.5]
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = self.gyro
        m.angular_velocity_covariance = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = self.acc
        m.linear_acceleration_covariance = [0.05, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.05]
        self.pub.publish(m)


def main():
    rclpy.init()
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
