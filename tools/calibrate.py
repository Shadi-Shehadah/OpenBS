"""Record each motor's cad_tick: the servo reading when the lamp is in the CAD pose.

    python -m tools.calibrate [--port COM3] [--write]

Torque is switched OFF so you can move the lamp by hand. Pose it exactly like
the CAD reference (the pose the linkage viewer shows at 0/0), centre the
turntable, then press Enter. Without --write it only prints the YAML lines.
"""

import argparse
import re

from lamp.config import MOTORS, load_config
from lamp.drivers.servos import STS3215Bus


def update_yaml(path, ticks: dict[str, int]) -> None:
    text = path.read_text()
    for name, t in ticks.items():
        text, n = re.subn(rf"(^\s*{name}:\s*\{{[^}}]*cad_tick:\s*)\d+", rf"\g<1>{t}", text, flags=re.M)
        if n != 1:
            raise SystemExit(f"could not find cad_tick for {name} in {path}")
    path.write_text(text)


def main(argv=None):
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=cfg.servo.port)
    ap.add_argument("--write", action="store_true", help="write the values into config/robot.yaml")
    args = ap.parse_args(argv)

    bus = STS3215Bus(cfg, port=args.port)
    try:
        bus.set_torque(False)
        input("Torque off. Put the lamp in the CAD pose, then press Enter...")
        ticks = bus.read_ticks(MOTORS)
    finally:
        bus.close()

    for n in MOTORS:
        print(f"  {n}: cad_tick: {ticks[n]}")
        m = cfg.motor(n)
        for lim in (m.min, m.max):   # warn if the limits would leave the servo's 0..4095 range
            t = ticks[n] + m.direction * lim * cfg.servo.ticks_per_rev / (2 * 3.141592653589793)
            if not 0 <= t <= 4095:
                print(f"    warning: {n} limit {lim * 57.2958:.0f} deg maps to tick {t:.0f}, outside 0..4095. "
                      "Re-seat the horn or change the servo's offset.")
    if args.write:
        update_yaml(cfg.source, ticks)
        print(f"written to {cfg.source}")
    else:
        print("Run again with --write to save these to config/robot.yaml.")


if __name__ == "__main__":
    main()
