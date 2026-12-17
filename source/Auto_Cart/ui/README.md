# Cart Navigation UI (draft)

A Flask web UI where an operator picks a destination on the map. The parking-decision
logic then turns that point into a spot where the whole cart fits.
The default backend is a **simulated cart** (`mock_backend.py`), so the UI can be built and
tested on a laptop without the robot. The ROS backend offers a read-only view of the real cart.

## Run
```bash
python3 -m venv venv && ./venv/bin/pip install -r requirements.txt
./venv/bin/python app.py            # open http://127.0.0.1:8080
```
Options:
- `--map path/to/map.yaml` sets the map (default: `maps/workshop_a2m12.yaml`, a slam_toolbox map of the workshop).
- `--speck-cells 6` clears isolated obstacle specks of up to 6 cells (0 keeps them all; see below).
- `--host 0.0.0.0` lets phones and laptops on the same Wi-Fi open the page (use this on the Jetson).

## What the operator sees
1. **Choose a destination.** Tap the map. To also choose which way the cart faces, drag before releasing.
2. **Confirm.** The backend checks the full cart footprint (1.52 × 0.76 m plus 5 cm padding)
   at that point and answers one of three ways:
   - *Spot is clear* (green): the cart fits at the chosen point.
   - *Spot adjusted* (orange): the nearest spot within 1.5 m that fits and that the cart can reach.
   - *No spot available* (red): nothing within 1.5 m.

   The dashed circle is the area the cart sweeps when it turns in place (radius 0.874 m).
3. **Go.** The cart drives the path, fixes its heading, and holds still for 1 s. It then
   reports **Parked**, or **Parked with offset** when it stopped instead of making many small corrections.
4. **Parking spot occupied.** If a temporary obstacle sits in the spot when the cart gets close,
   the cart stops and waits 8 s. If the spot is still blocked, the state becomes **Blocked**
   and the operator can press **Find another spot**.
5. **STOP** always zeroes velocity. It is a software stop and does not replace the physical E-stop.

The simulation tools at the bottom of the panel drop a box into the parking spot, so you can
test step 4.

## Files
| File | What it does |
|---|---|
| `app.py` | Flask routes: `/api/map`, `/api/config`, `/api/state`, `/api/propose`, `/api/confirm`, `/api/cancel`, `/api/stop` |
| `geometry.py` | Map loading, footprint collision check, planner, **parking-spot selection** (`propose_parking`) |
| `mock_backend.py` | Simulated cart: state machine, driving, settling, blocked-spot handling |
| `live_backend.py`, `run_live.sh` | Read-only ROS map, pose, odometry, scans, navigation goal, and battery |
| `cart_health.py` | Physical button feedback and individual sensor stream status |
| `ble_battery_read.py`, `battery_telemetry.py` | Beken status-only BLE reader and battery sample receiver |
| `templates/index.html`, `static/` | The page (canvas map + side panel), polling `/api/state` about every 150 ms |

## Moving to the real cart
The read-only ROS monitor is available through `bash run_live.sh`. See
[LIVE_READONLY.md](LIVE_READONLY.md) for deployment, sensor and button configuration, and battery integration.
The following is the design for a future, separately commissioned control mode:

| Method | ROS side |
|---|---|
| `get_map()` | `/map` (or the Nav2 global costmap) |
| `get_state()` | TF `map → base_link`, `/odom`, feedback from the parking node |
| `propose()` | parking node service: the same `propose_parking()` running on the costmap |
| `confirm()` | parking node action, which uses Nav2 `NavigateToPose` underneath |
| `cancel()` / `stop()` | cancel the action / publish zero `/cmd_vel` |

On the real cart, Nav2 handles the driving. Its tolerances, deadband and settle timing are tuned
on the robot (`StoppedGoalChecker` with `stateful: true`, the velocity smoother's `deadband_velocity`).

## Note about the map
The `workshop_a2m12` map has 835 separate obstacle blobs, and 473 of them are only 1–2 pixels.
Inflated by the cart's size, these specks block most of the floor. Nav2's static layer has the
same problem, so clean the map before navigating (for example with `--speck-cells`, or by
editing the `.pgm`).
