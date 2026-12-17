# Cart URDF (from `cad/Full_Assembly_Simplified.STEP`, Dec 2026)

Rebuilt with `tools/cad_to_urdf/build_v2.py` + `urdf.py` when the motors, lidars and camera changed.
Every **PLACEHOLDER** in `cart.urdf` is a guess that needs a real number.

## What was measured from the STEP file (and what was not in it)

| Item | Value |
|---|---|
| Frame footprint (L x W) | 1.519 m x 0.760 m |
| Floor to frame bottom / to top tray | 0.203 m / 0.889 m (new caster and lidar mounting plates under the frame) |
| Casters | 6 in, swivels at ±0.576 m fore/aft, ±0.304 m left/right, 44 mm trail. One caster sits 3.2 mm high in the CAD (mate issue); the model puts all four on the floor. |
| Lidars (4 corners) | centre of body at ±0.708 m, ±0.331 m, 0.181 m above the floor, hanging upside down |
| Drive wheels | **not in the CAD** (it still has the old hub motors): AmpFlow E30-400-24 + 27:1 reducer + 6 in x 1.5 in wheel, modelled as a 76.2 mm radius, 38.1 mm wide cylinder. Axle at the middle of the length (the old CAD wheel sat 28 mm forward of it, not confirmed), left/right at ±0.339 m (where the old CAD wheel was). |
| Depth camera (D455) | **not in the CAD**: on the front face of the front top tube (25.4 x 50.8 mm), centred, so 0.774 m forward of the axle and 0.838 m above the floor, pitched 15° down |
| Chassis mass | 48.5 kg: frame and trays (aluminium), caster plates (steel), 4 x 0.19 kg lidars, 2 x ~4 kg motor + reducer |
| Lidar mounting plate | only 1 of 4 is in the CAD; its mass is counted, but it is left out of the visual mesh so all four lidars see alike |

## Frames

ROS convention (REP-103): **X forward, Y left, Z up**, meters, kilograms.
SolidWorks uses Y up, so the conversion is ROS(x, y, z) = SW(z, x, y).

* `base_link`: the midpoint of the drive axle (76.2 mm above the floor). This is the root link.
* `base_footprint`: on the floor directly below `base_link`.
* `wheel_left` and `wheel_right`: continuous joints about Y. These are the two driven joints.
* `caster_<front|rear>_<left|right>_fork` and `_wheel`: passive swivel (Z) and roll (Y) joints.
* `lidar_<corner>`: frames for the 4 corner RPLIDAR A2M12 2D lidars, at the center of each lidar body, rolled 180° because they hang upside down.
* `imu_link`: a PLACEHOLDER at the center of the bottom tray.
* `camera_link`: D455 block on the front face of the front top tube, centered left/right, pitched 15° down (the tilt is a starting value).

**Front:** the cart is symmetric, so the camera end defines the front: SolidWorks **+X** in the new STEP.
SolidWorks Y is up, so ROS(x, y, z) = SW(x, -z, y).


## Collisions

Collisions use simple primitives so the physics runs fast and stably:

* Chassis: boxes for the bottom deck, the top deck, the 4 legs and the 4 corner sensors.
* Drive wheels: cylinders.
* Caster wheels: spheres. Spheres roll smoothly in every direction, which avoids the
  edge-catching you get from cylinder colliders.

The detailed STL meshes are visual only.

## Placeholders to replace

1. Drive limits: 6.2 N·m and 22.1 rad/s at the wheel: the driver's 10 A rated current (see `docs/hardware.md`). The motors' own spinning inertia (geared up 27:1) is not modelled.
2. ~~Corner sensor model~~ Done: RPLIDAR A2M12. Mounted upside down (frames rolled 180°). Still to confirm: exact scan-plane height.
3. The IMU position.
4. The D455 tilt (15° for now), the bracket, and the drive motors, once they are in CAD.
5. Payload. None is modelled yet.

## Importing into Isaac Sim 6.1

1. Use the repo as it is. `urdf/cart.urdf` finds its meshes in `../meshes/`, so keep the folder layout.
2. In Isaac Sim, go to **File > Import** and choose `cart.urdf`. In the importer options:
   * **Base Type: Mobile.** The choices are Source, Fixed and Mobile. "Source" fell back to Fixed for
     this file and added a `root_joint` that bolts the cart to the world (wheels spin, cart stays put).
     If a `/cart/Physics/root_joint` ever appears, select it and choose **Deactivate**.
   * Joint drive for the wheels: **velocity**, with stiffness 0 and damping around 10 to 50.
   * The caster joints should have **no drive**. Set their stiffness and damping to 0 after import.
   * Leave "collision from visuals" **off**, so the primitives above are used.
3. Add a ground plane, press Play, and check that the cart sits flat on all 6 wheels.
4. To drive it, give both wheels the same velocity target and the cart should go straight.
   Opposite targets should make it spin in place.

For Isaac Lab, convert the file with the URDF converter script:
`./isaaclab.sh -p scripts/tools/convert_urdf.py cart_description/urdf/cart.urdf cart_description/usd/cart.usd`.
Run it with `--help` first to see the flags in your version (fixed base, joint drive type, and so on).

## Quick physics check (PyBullet, not Isaac)

* **Settling:** the cart comes to rest flat, with a pitch of 0.03°, and sits on its wheels at the expected height.
* **Straight:** both wheels at 5 rad/s for 4 s gives 1.65 m forward with 0.15° of heading drift.
* **Spin in place:** opposite wheel speeds give 131° of turn in 3 s, against 139° for ideal no-slip wheels. The casters scrub a little, which is normal.
* **Load sharing:** the drive wheels carry about 99% of the weight and the casters almost nothing. The chassis center of mass is within 8 mm of the drive axle.
  * This is good for traction when the cart is empty.
  * On a rigid six-wheel frame, the real load split depends on millimeter-level height differences and on where the payload sits.
  * A small spring suspension on the drive wheels is the usual fix. We can add it to the model as a sprung prismatic joint when we get there.

`tools/cad_to_urdf/` (at the repo root) holds the scripts that generated these files from the STEP file, so they can be rebuilt after CAD changes.
