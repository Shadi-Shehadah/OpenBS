"""Move the motors by hand from the terminal, checked against the linkage.

    python -m tools.jog --sim          try it without hardware
    python -m tools.jog [--port COM3]  real servos via the Waveshare adapter

Commands (angles in degrees from the CAD pose, like the linkage viewer):
    arm 30          set one motor        (turntable / arm / head)
    head -20        negative angles are absolute too
    head +=5        nudge one motor (head -=5 to nudge down)
    pitch -20       aim the head at an absolute pitch, keeping the arm
    look 0.35 0.1 0 aim at a point on/above the table (metres, base frame)
    neutral         go to the neutral pose
    status          positions, head pitch, servo temperature/voltage
    off / on        torque off (move by hand) / on
    q               quit (torque off)

Every command goes through the same guard as the robot: software limits plus
"the linkage must close", so a typo can't jam the mechanism.
"""

from __future__ import annotations

import argparse
import math

import numpy as np

from lamp.config import MOTORS, load_config
from lamp.drivers.servos import FakeServoBus, STS3215Bus, UnsafeCommand
from lamp.kinematics import LampKinematics, UnreachableError
from lamp.motion import joint_trajectory

STEPS_PER_MOVE = 25


def describe(kin, q) -> str:
    st = kin.forward(q)
    deg = ", ".join(f"{n} {math.degrees(a):+.1f}" for n, a in zip(MOTORS, q))
    return f"{deg}  |  head pitch {math.degrees(st.head_pitch):+.1f} deg, mouth {np.round(st.head * 1000).astype(int)} mm"


def run(bus, kin, line: str, q: np.ndarray) -> np.ndarray:
    parts = line.split()
    cmd, args = parts[0].lower(), parts[1:]
    goal = q.copy()
    if cmd in MOTORS and len(args) == 1:
        i, a = MOTORS.index(cmd), args[0]
        if a[:2] in ("+=", "-="):                       # nudge: head +=5 / head -=5
            goal[i] = q[i] + math.radians(float(a[2:])) * (1 if a[0] == "+" else -1)
        else:                                           # absolute: head -20
            goal[i] = math.radians(float(a))
    elif cmd == "pitch" and len(args) == 1:
        goal[2] = kin.head_for_pitch(q[1], math.radians(float(args[0])))
    elif cmd == "look" and len(args) == 3:
        goal = kin.look_at([float(a) for a in args], q)
    elif cmd == "neutral":
        goal = np.array(kin.config.neutral_pose)
    elif cmd == "status":
        print(describe(kin, q))
        for n, s in bus.read_status().items():
            print(f"  {n:10s} {s.voltage:4.1f} V  {s.temperature:3.0f} C  load {s.load:+.2f}")
        for f in bus.safety_faults():
            print("  SAFETY:", f)
        return q
    elif cmd in ("off", "on"):
        bus.set_torque(cmd == "on")
        if cmd == "on":   # re-read where the lamp was left
            pos = bus.read_positions()
            q = np.array([pos[n] for n in MOTORS])
        print("torque", cmd)
        return q
    else:
        print("?  type 'help' for commands")
        return q

    clamped = kin.clamp(goal)
    if not np.allclose(clamped, goal):
        print("clamped to limits: " + ", ".join(f"{n} {math.degrees(a):+.1f}" for n, a, b in zip(MOTORS, clamped, goal) if a != b))
    goal = clamped
    if not kin.is_safe(goal):
        raise UnsafeCommand("linkage can't close there")
    for p in joint_trajectory(q, goal, STEPS_PER_MOVE)[1:]:
        bus.write_positions(dict(zip(MOTORS, p)))
    print(describe(kin, goal))
    return goal


def main(argv=None):
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="fake servos instead of the adapter")
    ap.add_argument("--port", default=cfg.servo.port)
    args = ap.parse_args(argv)

    kin = LampKinematics(cfg)
    bus = FakeServoBus(cfg, guard=kin.is_safe) if args.sim else STS3215Bus(cfg, guard=kin.is_safe, port=args.port)
    try:
        pos = bus.read_positions()
        q = np.array([pos[n] for n in MOTORS])
        if not kin.is_safe(q):
            print("Lamp is outside its safe range: " + ", ".join(f"{n} {math.degrees(a):+.1f}" for n, a in zip(MOTORS, q)))
            print("Torque stays off. Check cad_tick calibration (tools/calibrate.py) or move it by hand.")
            return
        print(describe(kin, q))
        bus.set_torque(True)
        while True:
            try:
                line = input("jog> ").strip()
            except EOFError:
                break
            if not line:
                continue
            if line in ("q", "quit", "exit"):
                break
            if line == "help":
                print(__doc__)
                continue
            try:
                q = run(bus, kin, line, q)
            except (UnsafeCommand, UnreachableError, ValueError) as e:
                print("refused:", e)
    finally:
        try:
            bus.set_torque(False)
        finally:
            bus.close()


if __name__ == "__main__":
    main()
