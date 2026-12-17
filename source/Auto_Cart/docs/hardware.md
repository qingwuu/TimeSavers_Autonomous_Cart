# Hardware list

Specs below come from the product pages (read 2026-10-25; drive motors 2026-12-04).

| Part | Model | Key specs | Used in the sim as |
|---|---|---|---|
| Drive motors (x2) | [AmpFlow E30-400-24](https://www.ampflow.com/electric-wheel-motors/) brushed DC motor + 27:1 chain reducer + 6 in x 1.5 in solid rubber wheel, with encoder (512 PPR + index) | 24 V; 5700 rpm no-load; stall 1500 oz-in (10.6 N·m); no-load 3.2 A; R 0.089 Ω; Kt 5.63 oz-in/A (0.0398 N·m/A); Kv 240 rpm/V; 5.9 lb motor. At the wheel: 211 rpm = 1.68 m/s no-load | `wheel_left` / `wheel_right`: 1.1 kg wheel, joint limit 6.2 N·m (at the driver's 10 A) and 22.1 rad/s; motor + reducer ~4 kg each in `base_link` |
| Motor drivers (x2) | Brushed DC, USB controlled (Amazon B0GZ4BJ5DR) | 5.5-26.7 V supply, **10 A rated output**, 200 W max motor power at 24 V, PWM 1-20 kHz, reverse-polarity, over-temperature and over-current protection | Not modelled. The sim drives the wheel joints directly, with the torque the 10 A limit gives (6.2 N·m at the wheel). |
| IMU | [SYD Dynamics TransducerM TM151 9-axis AHRS](https://www.robotshop.com/products/transducerm-ahrs-9-axis-imu-for-robotics-autonomous-vehicles-tm151-tm171) | Roll/pitch/yaw, quaternion and raw IMU output, up to 400 Hz, 40 x 34 x 12.6 mm | `imu_link` (position still a placeholder) |
| Corner lidars (x4) | [Slamtec RPLIDAR A2M12](https://www.slamtec.com/en/Lidar/A2Spec) | 2D 360°, 0.2-12 m, 16K samples/s, 5-15 Hz scan (10 Hz default), 0.225° resolution, UART 256000 bps, 190 g, 76 x 41 mm | `lidar_*` frames, 0.19 kg each inside `base_link` |
| Depth camera | [Intel RealSense D455](https://www.digikey.com/en/product-highlight/i/intel/d455-realsense-depth-cameras) | | `camera_link` |
| Computer | NVIDIA Jetson Orin Nano | | Not modelled |

## Notes for wiring and software

* **(Old hub motors, kept for reference.)** UUMotor SVB6 6.5 in 600 W hub motor with StepperOnline BLD-530S brushless drivers.
* **The driver uses the Hall sensors, not the encoder.** The motor's 1024-line encoder (4096 counts per turn in quadrature) is not read by the BLD-530S. For odometry, wire the encoder to something that can count quadrature pulses (a small microcontroller, or Jetson GPIO if fast enough). The other option is to read speed from the driver over Modbus.
* **Commanding speed.** The cleanest route is RS-485 / Modbus from the Jetson (through a USB to RS-485 adapter), one address per driver. The analog speed input is the simpler but noisier alternative.
* **Current limit.** The driver peaks at 30 A while the motor's peak is 45 A. So the usable peak torque is set by the driver, which is why the sim uses the 20 N·m rated torque as the limit.
* **Four 360° lidars at the corners.** Mounted under the frame, each one's view is partly blocked by the frame and wheels. Together they cover all around the cart. Each one has its own UART/USB link to the Jetson.
* **Top speed.** The AmpFlow units reach 1.68 m/s with no load (5700 rpm / 27 on a 152 mm wheel). Software limits the cart to 1.5 m/s empty and 1.0 m/s at full load (ros/load_estimator.py).
* **Load sensing (ros/load_estimator.py).** The cart finds its load from wheel torque vs acceleration. In the sim the
  torque comes from Isaac's /joint_states. On the real cart it has to come from motor current (torque = torque
  constant x current; E30-400-24: 0.0398 N·m/A, x27 at the wheel). Check whether the motor driver reports current; if not, a current sensor on each
  motor supply line is needed.

## Real cart bring-up (2026-12-05)

What was found and tested on the real cart (Jetson Orin Nano dev kit, motors on blocks):

- **Jetson:** L4T R39.2.1 on Ubuntu 24.04 with **ROS 2 Jazzy** (the sim uses Humble; a few Nav2 settings may differ).
  RealSense software and the rplidar_ros driver (`~/rplidar_ws`) are installed.
- **Motor drivers:** the fitted drivers are "INPUT DC24V50A" modules with a 4-pin signal plug A+ A- B+ B-
  (one input per direction, PWM on each), not the 10 A USB drivers listed above. A- and B- go to Arduino GND.
- **Arduino Uno pin map** (firmware: `firmware/cart_drive/cart_drive.ino`):
  left driver D6 = forward, D5 = reverse; right driver D10 = forward, D11 = reverse;
  left encoder D2 + D4, right encoder D3 + D7 (13 824 counts per wheel turn).
  A blank Arduino let the drivers read floating pins as "go": the motors ran away. The firmware holds the pins
  low from power-up; still fit 10 kΩ from D5, D6, D10, D11 to GND (the pins float for 1-2 s after any reset),
  and never reset or re-flash the Arduino with the motor power on.
- **Wheels:** both directions and both encoders work; at PWM 30/255 a wheel turns ~1.25 times/s with no load.
  The right side has more drag (12-30 % slower open loop, a stiff spot once per wheel turn: check chain/sprocket).
  Closed-loop speed mode evens it out (gains `K 0.003 0.05`, sent after each reset).
- **Lidars** (all 4 healthy, RPLIDAR A2M12 fw 1.32), by CP2102 adapter serial:
  front-left 34da2b8d…, front-right 7e5ac2d9… (most blocked by the frame), rear-left 90f8ae5b…, rear-right 1dd6129d….
  Launch: `ros/launch/lidars_real.launch.py` (/scan_<corner>, 11-12 Hz). Each sees ~56 % of its circle
  (the rest is the frame and wheels). The motor needs DTR on plus the MOTOR_PWM command.
  USB hubs hang when a CP2102 port is closed (the adapter plugged straight into the Jetson never did): after
  stopping the lidars, replug the hub. While they run, the hub stays up.
- **IMU:** TM151 on the Jetson's USB-C port (STM32 VCP 0483:5740), streams roll/pitch/yaw, gyro, accel at 50 Hz
  without configuration. Reader: `tools/imu_tm151_read.py`.
- **Depth camera:** D455, needs a USB 3 port (blue) on the Jetson.
- **Fixed device names:** `hardware/udev/99-auto-cart.rules` (install with sudo, motor power off).

## E-stop and buttons (2026-12-06)

- Two e-stops, normally-closed contacts in series: Arduino D8 -> e-stop 1 -> e-stop 2 -> GND (common ground is on a
  Jetson GND pin, shared with the Arduino through USB). Closed = OK; pressed or broken wire = stop.
- Two buttons (meaning to be decided): D12 and D13 to the same GND, pressed = LOW. D13 also has the board LED.
- Lessons: a switch must pull the pin to GND (to 3.3 V or 5 V it reads HIGH both ways); never use D0/D1 (USB serial);
  Jetson header pins have no pull-up and take 3.3 V at most.
- Firmware cart_drive 0.3.3: on a press each wheel brakes once against its direction of travel (checked every 5 ms),
  then all motors off and latched. "E" is refused while pressed; after release it stays latched until "E".
- Test, wheels lifted, 0.2 turns/s: brake done in 20 ms, wheels still within ~0.1 s, 56/56 re-enables refused while
  held, nothing restarted after release. (0.3.2 re-measured every 20 ms and shook a lifted wheel for 1.4 s.)
- Still to do: the same test on the ground with load, slowly first; the hardware power cut (delay relay on the 24 V);
  the 2.2 kOhm pull-downs on the driver inputs (uploads with motor power on twitched the left wheel ~1/15 turn).
