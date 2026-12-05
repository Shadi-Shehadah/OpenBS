# OpenBS

A 3D-printed desk-lamp robot that turns, nods and hops on cams in its base.

## Quick start (laptop, no hardware)

```bash
python -m venv .venv && source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python -m pytest
python -m lamp.main --sim                                # look at a point on the table
python -m lamp.main --sim --target 0.3 -0.25 0
python -m lamp.main --sim --point videos/video_up.mp4    # follow a pointing finger in a video
python -m lamp.main --sim --point fake                   # synthetic finger, no camera
python -m tools.jog --sim                                # drive the motors by hand
```

`--sim` swaps the servos for an in-memory fake and opens a 3D viewer with motor sliders.
Without `--sim` the same code drives the real STS3215 servos.

## Mechanism

Three motors: **turntable** (yaw), **arm** and **head**. The arm and head motors
don't drive joints directly; each turns the crank of a four-bar linkage:

- Lower four-bar: arm motor crank M1–P, rod P–R, disc plate turning about the elbow E
  on a fixed strut.
- Head four-bar (on the disc plate): head motor crank E2–C, head bracket C–D, grey bar E1–D.

Motor angles are degrees from the CAD pose (the pose in the CAD screenshots), the
same convention as the web linkage viewer. Pivot coordinates are in
`config/robot.yaml` → `linkage`. `lamp/linkage.py` solves both loops; a pose where
either loop can't close is refused before anything is sent to the servos.

The lower four-bar reaches toggle (crank and rod in line) at about −7° on the arm
motor, so the arm limit starts at 0°. The head can only cover a pitch window about
78° wide, and that window moves with the arm.

## On the Pi (ROS 2 Jazzy + RealSense)

The repo is cloned into the colcon workspace as `~/openbs_ws/src/OpenBS`. Its ROS 2
package `openbs_lamp` (in `ros/`) installs the `lamp` library along with its nodes.

```bash
# terminal 1, leave running: RealSense driver
ros2 launch realsense2_camera rs_launch.py

# terminal 2: build ONLY from the workspace root, then always source it
cd ~/openbs_ws && colcon build --packages-select openbs_lamp
source install/setup.bash
ros2 launch openbs_lamp pointing.launch.py
```

- `hand_tracker` subscribes to `/camera/camera/color/image_raw` and publishes
  `/lamp/finger_angle` (radians). Annotated frames are on `/lamp/hand_tracker/image`
  (view with `ros2 run rqt_image_view rqt_image_view`).
- `lamp_controller` turns the finger angle into linkage-checked motor angles on
  `/lamp/motor_commands` (names `turntable`, `arm`, `head`, radians from the CAD pose).
  No servo driver listens to that topic yet.
- MediaPipe lives in its own venv so its newer scipy/OpenCV don't replace the system
  ones other nodes use; the launch file runs `hand_tracker` with that venv's Python.
  One-time setup (already done on the Pi): `python3 -m venv --system-site-packages
  ~/.venvs/openbs-vision && ~/.venvs/openbs-vision/bin/pip install mediapipe==0.10.18`
  (0.10.21 has no Pi wheel). Plug the D435 into a blue USB 3 port: `lsusb -t` should
  show 5000M for it, not 480M.
- `robot.yaml` is copied into the install folder: rebuild after editing it, or run a
  node with `-p config:=/path/to/robot.yaml`. Don't use `--symlink-install` for this package.

## Hardware bring-up (servo bus adapter)

1. `pip install pyserial`. The Feetech servo SDK is vendored in `lamp/_vendor`.
2. Plug in the adapter, power the servos, then find the IDs:
   `python -m tools.servo_scan --port COM3` (on the Pi the default in `robot.yaml` is the
   adapter's `/dev/serial/by-id/...` path, which is `/dev/ttyACM0`).
   Fix `motors:` / `cams:` IDs in `config/robot.yaml` to match.
3. Calibrate: `python -m tools.calibrate --port COM3`. Torque goes off; pose the lamp
   like the CAD reference and press Enter. Add `--write` to save the `cad_tick` values.
4. Check each motor's `direction`: `python -m tools.jog --port COM3`, then `arm +=5`.
   The plate should tip forward. If a motor moves the wrong way, set `direction: -1`.
5. Then run `python -m lamp.main --port COM3 --target 0.35 0.1 0`.

## Layout

```
config/robot.yaml          every physical constant: linkage pivots, servo IDs, limits, calibration
lamp/config.py             loads robot.yaml (mm/degrees in the file, metres/radians in code)
lamp/linkage.py            solves the two four-bars from the two motor angles
lamp/kinematics.py         3D forward kinematics, head pitch, look-at, safety check
lamp/motion.py             eased joint-space trajectories, "turntable first" sequencing
lamp/drivers/servos.py     ServoBus interface, FakeServoBus, STS3215Bus (Feetech SDK)
lamp/_vendor/scservo_sdk   Feetech's FTServo_Python SDK (MIT), unmodified
lamp/vision/               pointing interface, finger-angle maths, MediaPipe HandDetector
lamp/behavior/point.py     finger angle -> lamp pose
lamp/sim/viewer.py         matplotlib 3D viewer
lamp/main.py               entry point
tools/servo_scan.py        ping the bus and list servo IDs
tools/calibrate.py         record cad_tick for each motor
tools/jog.py               move the motors from the terminal, guarded by the linkage
ros/openbs_lamp/           ROS 2 package: hand_tracker and lamp_controller nodes, launch file
setting_servo.py, test_servo.py   teammates' servo ID / motion scripts (COM12, Windows)
tests/                     maths, driver and behaviour tests, no hardware needed
```

## Conventions

- Base frame: origin on the table under the turntable axis, x forward, y left, z up.
- Metres and radians in code. Ticks and bus IDs appear only in `lamp/drivers/servos.py`.
- Nothing physical is hard-coded: change `config/robot.yaml`.
- Every driver has a fake, so new logic gets a test that runs on a laptop.
