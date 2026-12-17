#!/usr/bin/env python3
"""Drive the cart from the keyboard with WASD. Publishes /cmd_vel 10 times a second.

  w  forward        s  backward
  a  turn left      d  turn right      (combine with w/s to drive in a curve)
  x  stop (space works too)
  e  faster         q  slower
  Ctrl+C  stop and quit

Each key sets a direction that stays until you press another one; you don't need to hold keys.
Run: ~/Auto_Cart/tools/ros2.sh python3 /users/4/mkhit002/Auto_Cart/ros/teleop_wasd.py
"""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist

SPEED = 0.5        # m/s at start
TURN = 0.6         # rad/s at start
MAX_SPEED = 1.5    # m/s, same limit as the drive graph (tools/isaac_ros_drive.py)
MAX_TURN = 1.5     # rad/s


def main():
    rclpy.init()
    node = rclpy.create_node("teleop_wasd")
    pub = node.create_publisher(Twist, "cmd_vel", 10)
    speed, turn = SPEED, TURN
    lin, ang = 0, 0  # direction: -1, 0 or 1
    old = termios.tcgetattr(sys.stdin)
    print(__doc__.split("Run:")[0])
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                k = sys.stdin.read(1).lower()
                if k == "w":
                    lin = 1
                elif k == "s":
                    lin = -1
                elif k == "a":
                    ang = 1
                elif k == "d":
                    ang = -1
                elif k in "x ":
                    lin, ang = 0, 0
                elif k == "e":
                    speed, turn = min(speed * 1.25, MAX_SPEED), min(turn * 1.25, MAX_TURN)
                elif k == "q":
                    speed, turn = speed / 1.25, turn / 1.25
                print(f"\rspeed {speed:.2f} m/s  turn {turn:.2f} rad/s  "
                      f"moving: {['back', 'no', 'forward'][lin + 1]:7s} {['right', 'straight', 'left'][ang + 1]:8s}",
                      end="", flush=True)
            msg = Twist()
            msg.linear.x = lin * speed
            msg.angular.z = ang * turn
            pub.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        pub.publish(Twist())  # stop the cart on exit
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print()


if __name__ == "__main__":
    main()
