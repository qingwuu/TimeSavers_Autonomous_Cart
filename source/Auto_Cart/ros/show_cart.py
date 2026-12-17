#!/usr/bin/env python3
"""Publish the cart model so RViz can draw it (RobotModel display, Description Topic /robot_description).

Runs robot_state_publisher with cart.urdf. The URDF's relative mesh paths are rewritten to absolute
file:// paths, because RViz cannot resolve "../meshes" on its own. Wheel and caster angles come from
/joint_states (published by Isaac, later by the real cart).

Run: ~/Auto_Cart/tools/ros2.sh python3 /users/4/mkhit002/Auto_Cart/ros/show_cart.py
"""
import os
import subprocess
import tempfile
from pathlib import Path

repo = Path(__file__).resolve().parent.parent
urdf = (repo / "cart_description/urdf/cart.urdf").read_text()
urdf = urdf.replace("../meshes/", f"file://{repo}/cart_description/meshes/")

params = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
sim = "false" if os.environ.get("CART_REAL") == "1" else "true"  # real cart: CART_REAL=1
params.write(f"robot_state_publisher:\n  ros__parameters:\n    use_sim_time: {sim}\n    robot_description: |\n")
params.write("".join(f"      {line}\n" for line in urdf.splitlines()))
params.close()
try:
    subprocess.run(["ros2", "run", "robot_state_publisher", "robot_state_publisher",
                    "--ros-args", "--params-file", params.name])
except KeyboardInterrupt:
    pass
finally:
    os.unlink(params.name)
