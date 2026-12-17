# Cart UI 实车只读预览

默认 `python3 app.py` 仍然是模拟模式。实车预览沿用现有画布和车身示意图。
浏览器只读 Flask 的 `/api/map`、`/api/config`、`/api/state`。
实车模式的目标确认、取消、停止和模拟接口返回 HTTP 405。
ROS 节点订阅现有话题并读取 TF。它不发送导航请求，也不接管速度、相机、RViz 或传感器驱动。

## 1. 确认正在运行的 ROS 图

在 Jetson 新终端，使用与队友相同的 ROS 环境和 ROS_DOMAIN_ID。

```bash
source /opt/ros/jazzy/setup.bash
cd ~/cart-ui-preview
mkdir -p ~/jetson-test-logs
bash inspect_ros.sh map odom base_link | tee ~/jetson-test-logs/cart-ui-ros-inventory.log
```

| 确认项 | 对应数据 | 证据 |
| --- | --- | --- |
| 地图 | 现有 `nav_msgs/msg/OccupancyGrid`，常见 `/map` | 检查发布者、QoS、地图 frame、分辨率及 origin |
| 定位 | `map → odom` | AMCL、SLAM 或现有定位节点产生的 TF |
| 底盘位姿 | `odom → base_link` 或团队实际 base frame | 有连续而且本次有时间戳的 TF |
| 全局车位与朝向 | `map → base_link` | UI 从 TF 取 x、y 和 yaw |
| 速度 | 现有 `nav_msgs/msg/Odometry`，常见 `/odom`、`/odometry/filtered` | `child_frame_id` 匹配 base frame，`twist` 是里程计估计 |
| 计划线与任务结果 | 已存在的 `nav_msgs/msg/Path`、action status | 计划线需和地图同 frame。任务结果可先用 CLI 观察 |
| 电池 | 现有 `sensor_msgs/msg/BatteryState`，或下面的电池文件 | 确认发布者、时间戳、单位及数据来源 |

根据清单替换下面的示例话题。地图只打印元数据，避免打印所有像素。
如果地图端点是 VOLATILE，把采样命令里的 durability 改为 volatile，启动加 `--map-volatile`。

```bash
ros2 topic info /map -v
timeout 8s ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --field info --qos-durability transient_local
ros2 topic info /odom -v
timeout 8s ros2 topic echo /odom nav_msgs/msg/Odometry --once --qos-reliability best_effort
ros2 action info /navigate_to_pose
```

检查 TF 的 `tf2_echo` 由 timeout 自动结束。只收到 LiDAR、相机、IMU 或轮速，
或者只有 `odom → base_link`，都不足以得出全局地图上的位置。
请用现场熟悉的位置和车身朝向核对结果，确认 TF 的车头轴与画布上的车头一致。
界面使用已部署的地图发布者。地图 origin 支持平面旋转。
实车使用 Jetson 系统时间检查 TF/里程计时间戳，停更两秒时清掉当前数值。
续航、电量和停稳状态均以对应来源的实际数据为准。

## 2. 独立启动预览

本地预览进程只监听 Jetson 的 127.0.0.1:18080。用 `ss -ltn 'sport = :18080'`
确认端口空闲。已有仿真 UI 和队友的 ROS 进程可以继续运行。
如果当前 Python 缺少 Flask 或 NumPy，在本目录创建仅预览使用的依赖环境。

```bash
cd ~/cart-ui-preview
python3 -c 'import flask, numpy, rclpy, tf2_ros'
```

如果缺的是 Flask 或 NumPy：

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -c 'import flask, numpy, rclpy, tf2_ros'
```

首次可用手工样本验证网页的电池字段。这条命令写入一次有时间戳的样本，
网页会标为 Manual snapshot。以后用新的实时样本覆盖这个文件即可。

```bash
printf '%s\n' '{"source":"Phone app","voltage_v":25.8,"current_a":0,"power_w":0,"temperature_c":20}' |
  python3 battery_telemetry.py ~/cart-battery.json --manual
bash run_live.sh --battery-file ~/cart-battery.json
```

如果已经确认实际 ROS 电池话题，则可直接走 ROS。按已确认话题名替换示例。

```bash
bash run_live.sh --map-topic /map --base-frame base_link --odom-topic /odometry/filtered --battery-topic /battery_state
```

默认读取 `/plan`、`/scan` 和 `/goal_pose`。可以分别用 `--path-topic`、`--scan-topics`、
`--goal-topic` 更改话题。传空字符串可关闭对应图层，`--scan-topics` 支持逗号分隔多路扫描。
扫描点需要能变换到地图坐标系。目标和计划应使用地图 frame。计划线五秒未更新会隐藏。
若团队已运行 Nav2 并确认标准 action status 话题，
可追加 `--nav-status-topic /navigate_to_pose/_action/status`，显示最新目标的实际状态。
实测轨迹和车头朝向来自 TF。界面不会从零速度推断“已到达”。
实车监控页在前台约每 250 ms 刷新车位、速度、按钮和当前告警，约每秒刷新一次扫描图层、
障碍记忆图层、轨迹和历史告警。页面隐藏时暂停状态轮询，回到前台立即获取最新遥测。网页的 LiDAR 图层在
Jetson 上以 2 Hz 转换扫描点。雷达驱动和导航仍使用既有的原始话题和频率。
栅格改变时才重新请求地图。默认 `/api/state` 保留完整数据，`?compact=1` 返回实时短状态。

Jetson 本机访问 `http://127.0.0.1:18080`。Mac 可通过另一个 SSH 隧道访问：

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:18080:127.0.0.1:18080 me4054@10.131.238.66
```

在 Mac 的浏览器打开 `http://127.0.0.1:18080`。只停止预览时，在启动 `run_live.sh` 的终端按 Ctrl+C。

## 3. 自动电池遥测

手机 App 已能看到电池数据。先确认 App 名称和完整铭牌型号，以及厂家是否为该 BMS 固件
提供 Linux SDK、BLE 只读规范或现有网关。确认能读电压、电流、SOC、温度、单体和告警，
也确认手机和网关是否能同时连接。在这些信息确认前，可用手工样本验证网页链路。
Jetson 的 `tegrastats VDD_IN` 是模块功耗。整车电池卡需要电池侧数据。

### Jetson 直接从支持 Beken 协议的电池读取 BLE

项目包含独立的 `ble_battery_read.py`。它只发送已知的 Beken 状态查询。
先在手机 App 记下当前包电压、电流、SOC、温度和单体数量，再从手机 App 断开该电池的蓝牙连接，
让 Jetson 接手。下面用当前车的电池名称尾号 `C03244` 作例子。换电池时按实际设备名或地址修改。

```bash
cd ~/cart-ui-preview
python3 -m venv ~/cart-bms-venv
~/cart-bms-venv/bin/python -m pip install 'bleak>=0.22,<4'
bluetoothctl show
~/cart-bms-venv/bin/python ble_battery_read.py scan C03244
~/cart-bms-venv/bin/python ble_battery_read.py inspect C03244
```

核对设备身份和 `FFE0`、`FFE1` 通知以及 `FFE2` 查询通道后，再试读一帧。
如果在手机 App 确认是八个单体，可以给读取命令加 `--cells 8`。

```bash
~/cart-bms-venv/bin/python ble_battery_read.py once C03244
```

核对首帧的电压、SOC 和温度与手机读数一致后，再开始约每两秒一次的持续采集。
在另一个终端保持 `bash run_live.sh --battery-file ~/cart-battery.json` 运行。

```bash
~/cart-bms-venv/bin/python ble_battery_read.py watch C03244 |
  python3 battery_telemetry.py ~/cart-battery.json
```

网页上的读数来源应显示为 BLE BMS，`observed_at` 应持续更新。断开时，采集终端会报错，
网页会标示最近一条读数已过期。蓝牙服务不匹配或首帧无效时，先记录铭牌型号和固件版本，
再确认厂家支持的 Linux SDK、只读 BLE 协议或网关。

[Beken 状态协议参考实现](https://github.com/mkeguy106/bmsmon/blob/main/android/app/src/main/java/dev/joely/bmsmon/ble/BmsProtocol.kt)

### 接收已有网关或另一台 Jetson 的电池读数

若现有厂家网关能持续导出读数，让网关每秒输出一个 NDJSON 对象，字段使用 V、A、W、°C 和 Ah，
放电电流使用负值。 `soc_pct` 使用 0–100。 `observed_at` 使用实际采样的 Unix 秒。
不要给过期缓存填当前时间。字段未知时省略。支持 `voltage_v`、`current_a`、`power_w`、`soc_pct`、
`temperature_c`、`remaining_ah`、`full_capacity_ah`、`min_cell_v`、`max_cell_v`、`status`、`health`。
本机读取可将已验证的输出交给 `python3 battery_telemetry.py ~/cart-battery.json`。

如果电池数据已经进了另一台 Jetson 的 ROS 图，可以让两台 Jetson 在适用的同一 ROS 网络
共享这个话题。也可以把本预览包传到两台机器，并在另一台 Jetson 上通过一条 SSH 连接
发送精简 JSON。替换实际话题与地址。先让两台 Jetson 的时间同步。

```bash
# 在有 BatteryState 的那台 Jetson 上执行
source /opt/ros/jazzy/setup.bash
cd ~/cart-ui-preview
python3 ros_battery_stream.py /battery_state |
  ssh me4054@10.131.238.66 'python3 ~/cart-ui-preview/battery_telemetry.py ~/cart-battery.json'
```

网页 Jetson 运行 `bash run_live.sh --battery-file ~/cart-battery.json`。
接收端原子替换样本文件，按实际读数时间显示。超过八秒标成旧数据。

## 4. 实体按钮与传感器状态

实车页面自动发现 ROS 图里的 LaserScan、Imu、CameraInfo、Range、MagneticField 和 NavSatFix 数据流。
除按钮反馈外，监控只检查收到消息的时间。CameraInfo 表示相机内参流，不能验证图像帧质量。
LiDAR 行分别显示发布者消失或消息超时。要让四个 LiDAR 在启动时都显示，并单独识别哪个 USB 设备消失，
在本目录创建 `cart_health.local.json`，用四个已验证的扫描话题和各自稳定的串口别名填表。
优先使用 `/dev/serial/by-id/`，也可使用核实过的 `/dev/serial/by-path/`。
网页把设备名称和 ROS 话题分两行显示。话题中有明确方向时，LiDAR 会显示例如 `Front-left LiDAR`。
如果话题只有编号或位置不明确，用配置中的 `label` 填写实车上的安装位置。
USB 设备消失可能来自拔线、Hub 掉电或 USB 枚举故障。另一路传感器发布正常时仍会单独显示。

在 Jetson 上用同一 ROS 环境做只读检查：

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list -t | grep -Ei 'estop|e[_-]stop|emergency|home|button|safety|LaserScan|CameraInfo|sensor_msgs/msg/Imu'
ros2 node list | grep -Ei 'lidar|rplidar|button|safety|gpio'
ls -l /dev/serial/by-id/ /dev/serial/by-path/ 2>/dev/null
```

对每个实际扫描话题运行 `ros2 topic info -v <扫描话题>` 确认发布节点。
如果节点公开了这个参数，用 `ros2 param get <发布节点> serial_port` 对照串口别名。
如果参数返回 `/dev/ttyUSBn`，用上述列表找同一目标的稳定别名，并核对实际安装位置。
ROS 图可能包含融合后的 `/scan`。四个硬件条目应分别使用四路原始话题。

实体 E-stop 和 Home 需要队友现有驱动发布**当前读回状态**。先核对话题类型、字段、有效值和实际发布周期。
支持 `std_msgs/msg/Bool`、已安装的自定义消息字段、以及 `std_msgs/msg/String` 里的 JSON 字段。
一条只有按下事件的消息无法表示当前电平。只有事件且没有周期性读回时，网页会标示未知或超时。
E-stop 的 `Active` 或 `Inactive` 表示收到的反馈，不能替代物理急停和现场安全确认。

下面条目是配置格式示例。把话题和串口替换成实机核实的值，为其余三台 LiDAR 各加一项。
布尔值和数字必须与消息字段类型一致，`active_value` 要按证实的极性写。未确认的按钮先从配置里省略。

```json
{
  "buttons": {
    "estop": {
      "topic": "/example/estop_feedback",
      "type": "std_msgs/msg/Bool",
      "field": "data",
      "active_value": true,
      "timeout_s": 2
    },
    "home": {
      "topic": "/example/home_feedback",
      "type": "std_msgs/msg/Bool",
      "field": "data",
      "active_value": true,
      "timeout_s": 2
    }
  },
  "sensors": {
    "/example/lidar/front/scan": {
      "label": "Front LiDAR",
      "type": "sensor_msgs/msg/LaserScan",
      "device": "/dev/serial/by-id/REPLACE_WITH_VERIFIED_ID",
      "timeout_s": 2
    }
  }
}
```

应用配置时只重启预览，仍用 `bash run_live.sh --battery-file ~/cart-battery.json`。
如果按钮使用工作区的自定义消息，启动网页前先 source 对应工作区的 `install/setup.bash`。
网页数据在 `curl -fsS http://127.0.0.1:18080/api/state` 返回的 `device_health` 字段。

## 停车原因与告警

`Motion and stop reason` 根据新鲜的轮式里程计区分行驶、停稳和移动状态未知。
停车依据来自底盘急停回读、驱动状态、碰撞监控或速度区域的事件，以及本次观察到的导航任务终态。
导航成功、取消或中止是导航结果。控制器给出停车指令时，仍需里程计才能确认实车停稳。
`Alerts` 汇总 ROS Diagnostics、传感器错误和遥测异常，展开后可查看过去五分钟的控制器事件。

Arduino 底盘驱动可以把现有串口状态帧中的 `estop_active`、`drive_state`、`d12_pressed` 和
`d13_pressed` 发布为 `/cart/status` 上的 `std_msgs/msg/String` JSON。急停回读为 true
表示常闭回路打开，原因可能是按下急停或断线。Home 按钮的物理接线核实后，需为底盘驱动
设置 `home_button_pin` 为 12 或 13，它才会在状态里提供 `home_pressed`。
网页配置中的两个按钮都可以使用 `/cart/status`，字段分别为 `estop_active` 和 `home_pressed`，
有效值均为布尔型 true。底盘驱动下次按团队流程启动后，再确认话题和实车反馈。

## 5. 实车导航进度的后续接口

模拟版的点击、请求停车建议和确认仍可以在模拟模式下演示。
后续给实车开放控制时，操作员选点应用最终导航地图的坐标系，停车决策由有实车 footprint
和障碍物信息的团队导航节点负责。导航任务通常走 Nav2 NavigateToPose 或团队停车 action。
应由现有导航 action 给出接受、执行、取消和完成，实际位置、朝向、速度继续来自 TF 和里程计。
目标朝向和实测停止朝向可以分别显示。需完成独立的实车控制验收后再开放。
