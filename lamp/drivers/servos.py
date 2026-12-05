"""Servo bus: one interface, a fake for --sim, and the real ST3215 bus.

Everything above this module speaks radians (from the CAD pose) and motor
names. Ticks and bus IDs exist only here. Two safety layers live in the base
class, so no backend can skip them:
  1. each motor is clamped to its software limits;
  2. an optional guard (normally LampKinematics.is_safe) rejects motor
     combinations where the linkage would jam.

The real bus uses Feetech's FTServo_Python SDK (`scservo_sdk`, vendored in
lamp/_vendor/), the upstream of the SDK Waveshare ships with its bus servo
adapter. Only its basic calls are used: PortHandler, sms_sts, ping, ReadPos,
SyncWritePosEx + groupSyncWrite, WheelMode, WriteSpec, read/write1ByteTxRx,
read2ByteTxRx.
"""

from __future__ import annotations

import math
import warnings
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Callable

from lamp.config import MOTORS, MotorConfig, RobotConfig

# ST3215 memory table (same addresses in Feetech's sms_sts.py and Waveshare's sts.py)
ADDR_MODE = 33              # 0 = position, 1 = wheel (continuous)
ADDR_TORQUE_ENABLE = 40
ADDR_PRESENT_LOAD = 60      # sign in bit 10, 0.1 % units
ADDR_PRESENT_VOLTAGE = 62   # 0.1 V
ADDR_PRESENT_TEMPERATURE = 63
ADDR_PRESENT_CURRENT = 69   # about 6.5 mA per unit
MAX_TICK = 4095


class UnsafeCommand(ValueError):
    """The guard refused a command (e.g. the linkage would jam)."""


@dataclass(frozen=True)
class ServoStatus:
    voltage: float          # V
    temperature: float      # deg C
    load: float             # signed fraction of max
    current: float          # A


def angle_to_ticks(angle: float, m: MotorConfig, ticks_per_rev: int) -> int:
    t = int(round(m.cad_tick + m.direction * angle * ticks_per_rev / (2 * math.pi)))
    if not 0 <= t <= MAX_TICK:
        raise ValueError(f"{m.name}: {math.degrees(angle):.1f} deg -> tick {t}, outside 0..{MAX_TICK}. "
                         "Check cad_tick calibration (tools/calibrate.py).")
    return t


def ticks_to_angle(ticks: int, m: MotorConfig, ticks_per_rev: int) -> float:
    return (ticks - m.cad_tick) * 2 * math.pi / ticks_per_rev / m.direction


class ServoBus(ABC):
    def __init__(self, config: RobotConfig, guard: Callable[[list[float]], bool] | None = None):
        self.config = config
        self.motors = dict(config.motors)
        self.cams = dict(config.cams)
        self.guard = guard
        self._commanded: dict[str, float] | None = None

    # ---- public API (radians from CAD pose, motor names) ----------------

    def write_positions(self, targets: dict[str, float], speed: int | None = None,
                        acc: int | None = None) -> dict[str, float]:
        """Command motors in one sync write. Angles outside the software limits are
        clamped; a pose the guard rejects raises UnsafeCommand and sends nothing.
        Returns the angles actually commanded."""
        clamped = {n: self.motors[n].clamp(a) for n, a in targets.items()}
        if self.guard is not None:
            if self._commanded is None:
                self._commanded = self.read_positions()
            pose = {**self._commanded, **clamped}
            if not self.guard([pose[n] for n in MOTORS]):
                raise UnsafeCommand("refused: " + ", ".join(f"{n} {math.degrees(pose[n]):.1f} deg" for n in MOTORS))
        tpr = self.config.servo.ticks_per_rev
        ticks = {self.motors[n].id: angle_to_ticks(a, self.motors[n], tpr) for n, a in clamped.items()}
        s = self.config.servo
        self._write_ticks(ticks, s.speed if speed is None else speed, s.acc if acc is None else acc)
        if self._commanded is not None:
            self._commanded.update(clamped)
        return clamped

    def read_positions(self, names=None) -> dict[str, float]:
        names = list(names or self.motors)
        ticks = self._read_ticks([self.motors[n].id for n in names])
        tpr = self.config.servo.ticks_per_rev
        return {n: ticks_to_angle(ticks[self.motors[n].id], self.motors[n], tpr) for n in names}

    def read_ticks(self, names=None) -> dict[str, int]:
        names = list(names or self.motors)
        raw = self._read_ticks([self.motors[n].id for n in names])
        return {n: raw[self.motors[n].id] for n in names}

    def set_cam_speeds(self, speeds: dict[str, int]) -> None:
        """Wheel-mode speed in steps/s (signed); 0 stops."""
        self._write_speeds({self.cams[n]: s for n, s in speeds.items()})

    def read_cam_ticks(self, name: str) -> int:
        """Raw 0..4095 shaft position of a cam, for stopping it lobe-up."""
        return self._read_ticks([self.cams[name]])[self.cams[name]]

    def read_status(self) -> dict[str, ServoStatus]:
        ids = {**{n: m.id for n, m in self.motors.items()}, **self.cams}
        raw = self._read_status(list(ids.values()))
        return {n: raw[i] for n, i in ids.items()}

    def safety_faults(self) -> list[str]:
        s = self.config.safety
        faults = []
        for name, st in self.read_status().items():
            if st.temperature > s.max_temperature_c:
                faults.append(f"{name}: {st.temperature:.0f} C > {s.max_temperature_c} C")
            if st.voltage < s.min_pack_voltage:
                faults.append(f"{name}: {st.voltage:.2f} V < {s.min_pack_voltage:.2f} V")
        return faults

    @abstractmethod
    def set_torque(self, enabled: bool) -> None: ...

    def close(self) -> None:
        pass

    # ---- backend hooks (IDs and ticks) ------------------------------------

    @abstractmethod
    def _write_ticks(self, ticks_by_id: dict[int, int], speed: int, acc: int) -> None: ...

    @abstractmethod
    def _read_ticks(self, ids: list[int]) -> dict[int, int]: ...

    @abstractmethod
    def _write_speeds(self, speed_by_id: dict[int, int]) -> None: ...

    @abstractmethod
    def _read_status(self, ids: list[int]) -> dict[int, ServoStatus]: ...


class FakeServoBus(ServoBus):
    """In-memory bus. Motors reach their target instantly; cams don't move."""

    def __init__(self, config: RobotConfig, guard=None, voltage: float = 8.0, temperature: float = 30.0):
        super().__init__(config, guard)
        tpr = config.servo.ticks_per_rev
        self.ticks = {m.id: angle_to_ticks(config.neutral_pose[i], m, tpr)
                      for i, m in enumerate(config.motors[n] for n in MOTORS)}
        self.ticks.update({i: 2048 for i in self.cams.values()})
        self.speeds: dict[int, int] = {}
        self.torque = False
        self.status = ServoStatus(voltage, temperature, 0.0, 0.0)
        self.writes = 0

    def set_torque(self, enabled: bool) -> None:
        self.torque = enabled

    def _write_ticks(self, ticks_by_id, speed, acc):
        self.ticks.update(ticks_by_id)
        self.writes += 1

    def _read_ticks(self, ids):
        return {i: self.ticks[i] for i in ids}

    def _write_speeds(self, speed_by_id):
        self.speeds.update(speed_by_id)

    def _read_status(self, ids):
        return {i: self.status for i in ids}


def load_sdk():
    """Return the servo SDK module, with a `packet(port)` factory added.

    Default: Feetech's FTServo_Python SDK, vendored as lamp._vendor.scservo_sdk.
    It is the upstream of Waveshare's STservo_sdk: same calls, but the packet
    class is `sms_sts` instead of `sts`. Waveshare's copy is used as a fallback.
    """
    try:
        from lamp._vendor import scservo_sdk as sdk
        sdk.packet = sdk.sms_sts
        return sdk
    except ImportError as e:   # pyserial missing, most likely
        error = e
    try:
        import STservo_sdk as sdk
        sdk.packet = sdk.sts
        return sdk
    except ImportError:
        raise ImportError(f"servo SDK unavailable: {error} (pip install pyserial)") from error


class STS3215Bus(ServoBus):
    """ST3215 / STS3215 servos through a Waveshare bus servo adapter.

    Not yet run against hardware: check tools/servo_scan.py first, then
    tools/jog.py with small moves."""

    def __init__(self, config: RobotConfig, guard=None, sdk=None, port=None):
        super().__init__(config, guard)
        self.sdk = sdk or load_sdk()
        self.port = self.sdk.PortHandler(port or config.servo.port)
        if not self.port.openPort():
            raise IOError(f"cannot open {self.port.getPortName()}")
        if not self.port.setBaudRate(config.servo.baudrate):
            raise IOError(f"cannot set baud rate {config.servo.baudrate}")
        self.pkt = self.sdk.packet(self.port)
        # Cams are optional during bring-up: drop any that don't answer, with a warning.
        for name, sid in list(self.cams.items()):
            if self.ping(sid) is None:
                warnings.warn(f"cam {name} (id {sid}) not found on the bus; cam commands for it are disabled")
                del self.cams[name]
            else:
                self._check(self.pkt.WheelMode(sid), f"wheel mode {name} (id {sid})")

    def _check(self, result, what: str):
        """SDK calls return (comm, err) or (value, comm, err)."""
        comm, err = result[-2], result[-1]
        if comm != self.sdk.COMM_SUCCESS:
            raise IOError(f"{what}: {self.pkt.getTxRxResult(comm)}")
        if err:
            raise IOError(f"{what}: {self.pkt.getRxPacketError(err)}")
        return result[0] if len(result) == 3 else None

    def ping(self, sid: int) -> int | None:
        model, comm, _ = self.pkt.ping(sid)
        return model if comm == self.sdk.COMM_SUCCESS else None

    def set_torque(self, enabled: bool) -> None:
        for sid in [m.id for m in self.motors.values()] + list(self.cams.values()):
            self._check(self.pkt.write1ByteTxRx(sid, ADDR_TORQUE_ENABLE, int(enabled)), f"torque id {sid}")

    def _write_ticks(self, ticks_by_id, speed, acc):
        g = self.pkt.groupSyncWrite
        try:
            for sid, tick in ticks_by_id.items():
                if not self.pkt.SyncWritePosEx(sid, tick, speed, acc):
                    raise IOError(f"sync write: could not add id {sid}")
            comm = g.txPacket()
            if comm != self.sdk.COMM_SUCCESS:
                raise IOError(f"sync write: {self.pkt.getTxRxResult(comm)}")
        finally:
            g.clearParam()

    def _read_ticks(self, ids):
        return {i: self._check(self.pkt.ReadPos(i), f"read position id {i}") for i in ids}

    def _write_speeds(self, speed_by_id):
        for sid, speed in speed_by_id.items():
            self._check(self.pkt.WriteSpec(sid, speed, 0), f"wheel speed id {sid}")

    def _read_status(self, ids):
        out = {}
        for i in ids:
            v = self._check(self.pkt.read1ByteTxRx(i, ADDR_PRESENT_VOLTAGE), f"voltage id {i}")
            t = self._check(self.pkt.read1ByteTxRx(i, ADDR_PRESENT_TEMPERATURE), f"temperature id {i}")
            ld = self._check(self.pkt.read2ByteTxRx(i, ADDR_PRESENT_LOAD), f"load id {i}")
            cu = self._check(self.pkt.read2ByteTxRx(i, ADDR_PRESENT_CURRENT), f"current id {i}")
            load = (-(ld & 0x3FF) if ld & 0x400 else ld) / 1000.0
            out[i] = ServoStatus(v / 10.0, float(t), load, (cu & 0x7FFF) * 0.0065)
        return out

    def close(self) -> None:
        self.port.closePort()
