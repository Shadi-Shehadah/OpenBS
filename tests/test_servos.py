import math

import pytest

from lamp.config import load_config
from lamp.drivers.servos import (FakeServoBus, STS3215Bus, UnsafeCommand, angle_to_ticks,
                                 ticks_to_angle)
from lamp.kinematics import LampKinematics
from tests import fake_stservo as sdk

D = math.radians


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.fixture
def bus(cfg):
    sdk.BUS.clear()
    for m in cfg.motors.values():
        sdk.BUS[m.id] = sdk.Servo(m.cad_tick)
    for sid in cfg.cams.values():
        sdk.BUS[sid] = sdk.Servo()
    kin = LampKinematics(cfg)
    b = STS3215Bus(cfg, guard=kin.is_safe, sdk=sdk, port="TEST")
    yield b
    b.close()


# ---------------------------------------------------------------- conversions

def test_ticks_round_trip(cfg):
    m, tpr = cfg.motor("arm"), cfg.servo.ticks_per_rev
    assert angle_to_ticks(0, m, tpr) == m.cad_tick
    assert angle_to_ticks(D(90), m, tpr) == m.cad_tick + 1024
    for a in (D(5), D(33.3), D(59)):
        assert ticks_to_angle(angle_to_ticks(a, m, tpr), m, tpr) == pytest.approx(a, abs=2 * math.pi / 4096)


def test_tick_outside_servo_range_is_an_error(cfg):
    m = cfg.motor("turntable")
    with pytest.raises(ValueError, match="cad_tick"):
        angle_to_ticks(D(190), m, 4096)


# ---------------------------------------------------------------- real bus over the fake SDK

def test_opens_port_and_puts_cams_in_wheel_mode(cfg, bus):
    assert bus.port.is_open and bus.port.baudrate == cfg.servo.baudrate
    for sid in cfg.cams.values():
        assert sdk.BUS[sid].mem[33] == 1


def test_sync_write_sends_one_packet_and_servos_follow(cfg, bus):
    sent = bus.write_positions({"arm": D(30), "head": D(-20)})
    pkts = bus.pkt.groupSyncWrite.packets
    assert len(pkts) == 1 and set(pkts[0]) == {cfg.motor("arm").id, cfg.motor("head").id}
    got = bus.read_positions(["arm", "head"])
    assert got["arm"] == pytest.approx(sent["arm"], abs=1e-3)
    assert got["head"] == pytest.approx(sent["head"], abs=1e-3)
    assert bus.pkt.groupSyncWrite.data == {}   # params cleared for the next write


def test_limits_are_clamped(cfg, bus):
    sent = bus.write_positions({"turntable": D(200), "arm": D(-20)})
    assert sent["turntable"] == pytest.approx(D(170))
    assert sent["arm"] == pytest.approx(cfg.motor("arm").min)


def test_missing_cams_warn_instead_of_failing(cfg):
    sdk.BUS.clear()
    for m in cfg.motors.values():
        sdk.BUS[m.id] = sdk.Servo(m.cad_tick)
    with pytest.warns(UserWarning, match="cam_left"):
        b = STS3215Bus(cfg, sdk=sdk, port="TEST")
    assert b.cams == {}


def test_guard_blocks_linkage_jam(cfg):
    sdk.BUS.clear()
    for m in cfg.motors.values():
        sdk.BUS[m.id] = sdk.Servo(m.cad_tick)
    with pytest.warns(UserWarning):
        b = STS3215Bus(cfg, guard=lambda q: False, sdk=sdk, port="TEST")
    before = dict(sdk.BUS[cfg.motor("arm").id].mem)
    with pytest.raises(UnsafeCommand):
        b.write_positions({"arm": D(30)})
    assert sdk.BUS[cfg.motor("arm").id].mem == before   # nothing sent


def test_missing_servo_raises_with_sdk_message(cfg, bus):
    del sdk.BUS[cfg.motor("head").id]
    with pytest.raises(IOError, match="no status packet"):
        bus.read_positions(["head"])


def test_torque_and_status(cfg, bus):
    bus.set_torque(True)
    assert all(sdk.BUS[m.id].mem[40] == 1 for m in cfg.motors.values())
    st = bus.read_status()["arm"]
    assert st.voltage == pytest.approx(8.1) and st.temperature == 31
    assert bus.safety_faults() == []


def test_cam_speed(cfg, bus):
    bus.set_cam_speeds({"cam_left": 800})
    assert ("WriteSpec", cfg.cams["cam_left"], 800, 0) in bus.pkt.calls


# ---------------------------------------------------------------- fake bus

def test_fake_bus_starts_at_neutral_and_guards(cfg):
    kin = LampKinematics(cfg)
    b = FakeServoBus(cfg, guard=kin.is_safe)
    pos = b.read_positions()
    assert pos["arm"] == pytest.approx(cfg.neutral_pose[1], abs=1e-3)
    b.write_positions({"head": D(10)})
    assert b.writes == 1


def test_safety_faults(cfg):
    assert any("V <" in f for f in FakeServoBus(cfg, voltage=6.5).safety_faults())
    assert any("C >" in f for f in FakeServoBus(cfg, temperature=80).safety_faults())


# ---------------------------------------------------------------- real (vendored) SDK

def test_vendored_sdk_has_every_call_the_driver_uses():
    """The fake mirrors the SDK; this checks the SDK still matches the fake."""
    pytest.importorskip("serial")
    from lamp.drivers.servos import load_sdk
    real = load_sdk()
    assert real.__name__ == "lamp._vendor.scservo_sdk"
    assert real.packet is real.sms_sts and real.COMM_SUCCESS == sdk.COMM_SUCCESS
    for name in ("ping", "ReadPos", "SyncWritePosEx", "WheelMode", "WriteSpec", "write1ByteTxRx",
                 "read1ByteTxRx", "read2ByteTxRx", "getTxRxResult", "getRxPacketError"):
        assert callable(getattr(real.sms_sts, name)), name
    pkt = real.sms_sts(real.PortHandler("unused"))          # no I/O until a packet is sent
    assert pkt.SyncWritePosEx(2, 3000, 1500, 50)
    assert pkt.groupSyncWrite.data_dict[2] == [50, 3000 & 0xFF, 3000 >> 8, 0, 0, 1500 & 0xFF, 1500 >> 8]
