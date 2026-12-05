"""Ping every bus ID through the bus servo adapter and show which servos answer.

    python -m tools.servo_scan [--port COM3] [--max-id 20]
"""

import argparse

from lamp.config import load_config
from lamp.drivers.servos import load_sdk


def main(argv=None):
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=cfg.servo.port)
    ap.add_argument("--baud", type=int, default=cfg.servo.baudrate)
    ap.add_argument("--max-id", type=int, default=20)
    args = ap.parse_args(argv)

    sdk = load_sdk()
    port = sdk.PortHandler(args.port)
    if not port.openPort() or not port.setBaudRate(args.baud):
        raise SystemExit(f"cannot open {args.port} at {args.baud} baud")
    pkt = sdk.packet(port)

    expected = {m.id: n for n, m in cfg.motors.items()} | {i: n for n, i in cfg.cams.items()}
    found = []
    try:
        for sid in range(args.max_id + 1):
            model, comm, _ = pkt.ping(sid)
            if comm != sdk.COMM_SUCCESS:
                continue
            pos, _, _ = pkt.ReadPos(sid)
            found.append(sid)
            print(f"id {sid:3d}  model {model:5d}  position {pos:4d}  config: {expected.get(sid, '-')}")
    finally:
        port.closePort()

    if not found:
        print("No servos answered. Check servo power, the adapter's jumper/mode, port and baud rate.")
    missing = sorted(set(expected) - set(found))
    if missing:
        print("expected but not found:", ", ".join(f"{i} ({expected[i]})" for i in missing))


if __name__ == "__main__":
    main()
