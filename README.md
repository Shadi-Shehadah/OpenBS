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

## Hardware bring-up (Waveshare bus servo adapter)

1. Install the Waveshare `STservo_sdk` (see `requirements.txt`; it's not on PyPI).
2. Plug in the adapter, power the servos, then find the IDs:
   `python -m tools.servo_scan --port COM3` (Linux: `/dev/ttyUSB0`, `/dev/ttyACM0`).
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
lamp/drivers/servos.py     ServoBus interface, FakeServoBus, STS3215Bus (Waveshare SDK)
lamp/vision/               pointing interface, finger-angle maths, MediaPipe tracker
lamp/behavior/point.py     finger angle -> lamp pose
lamp/sim/viewer.py         matplotlib 3D viewer
lamp/main.py               entry point
tools/servo_scan.py        ping the bus and list servo IDs
tools/calibrate.py         record cad_tick for each motor
tools/jog.py               move the motors from the terminal, guarded by the linkage
tests/                     maths, driver and behaviour tests, no hardware needed
```

## Conventions

- Base frame: origin on the table under the turntable axis, x forward, y left, z up.
- Metres and radians in code. Ticks and bus IDs appear only in `lamp/drivers/servos.py`.
- Nothing physical is hard-coded: change `config/robot.yaml`.
- Every driver has a fake, so new logic gets a test that runs on a laptop.
