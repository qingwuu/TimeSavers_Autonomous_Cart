# Auto_Cart

Simulation and software for an autonomous factory material cart.

The cart has:
* 2 center drive wheels (differential drive)
* 4 casters
* 4 bottom corner range sensors
* an IMU
* 2 wheel encoders
* an Intel RealSense D455 depth camera on the front top bar

## Layout

| Folder | What is in it |
|---|---|
| `cad/` | STEP export of the simplified SolidWorks model. This is the source of truth for the geometry. |
| `cart_description/` | The robot description: `urdf/cart.urdf` and its `meshes/`. Read `cart_description/README.md`. |
| `tools/cad_to_urdf/` | Scripts that regenerate the meshes and URDF from the STEP file, and a quick PyBullet check. |
| `docs/` | Notes and pictures. |

## How we work

1. Changes are written and checked off the cluster, then pushed here.
2. On the MSI machine, the repo lives in your **private home folder**, not the shared group folder:
   ```
   cd ~
   git clone https://github.com/shunikshunik/Auto_Cart.git   # first time only
   cd ~/Auto_Cart && git pull                                 # every time something changed
   ```
3. Isaac Sim runs from the shared install. This launches it with the repo mounted and the ROS 2 Humble bridge set up:
   ```
   ~/Auto_Cart/tools/isaac.sh
   ```
4. ROS 2 tools (`ros2`, RViz) come from a container in your home folder (`~/ros2_humble.sif`, pulled once with
   `apptainer pull ros2_humble.sif docker://osrf/ros:humble-desktop`). Open a ROS 2 shell with:
   ```
   ~/Auto_Cart/tools/ros2.sh
   ```
   Both scripts use ROS domain 87 and localhost-only, so other users on the machine don't see our topics.
