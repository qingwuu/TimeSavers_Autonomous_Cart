# TimeSaver Autonomous Cart

Keep motor power isolated during setup and software startup. In an emergency, press a physical E-stop and verify the cart stops.

## 1. Set up the Jetson once

Use the commissioned Ubuntu 24.04 and ROS 2 Jazzy environment. Install Nav2 with `nav2_simple_commander`, SLAM Toolbox, `robot_state_publisher`, `sensor_msgs_py`, Fast DDS, and `realsense2_camera` with a compatible `librealsense`. Install `rsync`, `colcon`, `rosdep`, C++ build tools, `libyaml-cpp-dev`, and the Python packages `python3-serial`, `python3-yaml`, `python3-numpy`, `python3-scipy`, and `python3-venv`.

From the root of the delivered repository on the Jetson, copy the two workspaces into a fresh deployment.

```bash
mkdir -p "$HOME/Auto_Cart" "$HOME/rplidar_ws/src" "$HOME/jetson-test-logs" &&
  rsync -a --exclude='.DS_Store' --exclude='/ros/cpp/install/' --exclude='/run/' \
    source/Auto_Cart/ "$HOME/Auto_Cart/" &&
  rsync -a source/rplidar_ws/src/ "$HOME/rplidar_ws/src/"
```

After initializing and updating `rosdep`, build the LiDAR driver and C++ perception nodes on this Jetson.

```bash
source /opt/ros/jazzy/setup.bash &&
  rosdep install --from-paths "$HOME/rplidar_ws/src" "$HOME/Auto_Cart/ros/cpp/cart_fast" \
    --ignore-src --rosdistro jazzy -y &&
  (cd "$HOME/rplidar_ws" && colcon build --packages-select rplidar_ros) &&
  (cd "$HOME/Auto_Cart/ros/cpp" && colcon build --packages-select cart_fast)
```

Install the dashboard dependencies in the ROS Python environment.

```bash
source /opt/ros/jazzy/setup.bash &&
  cd "$HOME/Auto_Cart/ui" &&
  python3 -m venv --system-site-packages .venv &&
  .venv/bin/python -m pip install -r requirements.txt
```

Verify the four LiDAR adapter IDs against their physical corners, the D455 on USB 3, and serial access for the Arduino and IMU. Confirm the Arduino firmware and button mappings for this cart. [Device rules](source/Auto_Cart/hardware/udev/99-auto-cart.rules)

## 2. Start the cart and dashboard

On the Jetson, run this in terminal 1 and leave it running.

```bash
source /opt/ros/jazzy/setup.bash &&
  source "$HOME/rplidar_ws/install/setup.bash" &&
  cd "$HOME/Auto_Cart" &&
  ros2 launch ros/launch/explore_real.launch.py
```

In terminal 2, start the dashboard.

```bash
cd "$HOME/Auto_Cart" && bash ui/run_live.sh
```

Open `http://127.0.0.1:18080` on the Jetson. To use a Mac, enter the assigned Jetson username and IP below, leave the tunnel open, and open the same address on the Mac.

```bash
JETSON_USER='your-jetson-username'
JETSON_IP='your-jetson-ip'
ssh -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:18080:127.0.0.1:18080 "$JETSON_USER@$JETSON_IP"
```

For live battery status, start the commissioned battery reader or ROS publisher separately. Add `--battery-file "$HOME/cart-battery.json"` or `--battery-topic /your_battery_topic` to the dashboard command. Verify that readings update and become stale when the source is disconnected. Run the BLE examples from `~/Auto_Cart/ui`. [BLE setup](source/Auto_Cart/ui/LIVE_READONLY.md#3-自动电池遥测)

## 3. Verify before customer operation

1. With drive power isolated, verify live data from all four LiDARs, D455 depth and point cloud, IMU, odometry, physical buttons, and the dashboard. Check map position and heading.
2. Have the site technician verify the physical E-stop and independent motor power cutoff. This version can re-enable after a software stop if a motion command remains queued. Resolve and retest that behavior before customer operation.
3. In a supervised test area, verify stationary and raised obstacle detection, actual stopping, and A/B travel. After a map reset or restart, verify both destinations on the current map before issuing another trip.

## 4. Operate and shut down

1. At the intended point **A**, confirm **Ready to start** and click **Start exploration**. This can move the cart immediately. Verify that **A** was saved and supervise the run.
2. Stop exploration before starting a trip. With the cart stationary at the intended destination, click **Record B here**. Confirm A and B on the current map, then select **Go to A** or **Go to B**. Record both points again after a map reset or restart.
3. Use **Stop** during exploration or **Cancel trip** during a trip. Confirm the cart stops. To shut down, isolate motor power, then press `Ctrl+C` in both Jetson terminals. Closing the browser or SSH tunnel only disconnects the dashboard.
