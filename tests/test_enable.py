"""When the motor is switched on after the connect (no hardware needed)."""

import struct
import threading
from types import SimpleNamespace

import pytest

from hdrive_etc import HDriveETC, Mode

ACTUAL = 12.3  # deg


class Bus:
    """Shared bus with one drive that follows the controlword."""

    def __init__(self):
        self.slave = SimpleNamespace(input=b"", output=bytes(48))
        self.master = SimpleNamespace(slaves=[self.slave])

    def register_slave(self, handle):
        self.handle = handle

    def cycles(self, n=6):
        for i in range(n):
            position, _, torque, mode, cw = self.sent()
            sw = {0x06: 0x0231, 0x07: 0x0233, 0x0F: 0x0237}.get(cw & 0x0F, 0x0250)
            self.slave.input = struct.pack("<iihHbBBBH", round(ACTUAL * 10), i, 0, sw, mode, 0, 0, 0, 0) + bytes(80)
            self.handle.pdo_update(self.master, threading.Event())

    def sent(self):
        return struct.unpack_from("<iihbH", self.slave.output)

    def on(self):
        return self.sent()[4] & 0x0F == 0x0F


def drive(**kwargs):
    bus = Bus()
    motor = HDriveETC(slave_index=0, bus=bus, **kwargs)
    if not hasattr(bus, "handle"):
        bus.handle = motor
    bus.cycles()
    assert not bus.on()  # connected, nothing asked for
    return bus, motor


def test_set_mode_switches_on():  # scripts for 0.2.2 have no enable()
    bus, motor = drive()
    motor.set_mode(Mode.TORQUE)
    motor.set_torque(50)
    bus.cycles()
    assert bus.on() and bus.sent()[2:4] == (50, Mode.TORQUE)
    motor.stop()
    bus.cycles()
    assert bus.sent()[3] == Mode.STOP
    motor.set_mode(Mode.TORQUE)
    bus.cycles()
    assert bus.on()


@pytest.mark.parametrize("mode", [Mode.POSITION, Mode.PROFILE_POSITION])
def test_position_mode_without_target_stays(mode):
    bus, motor = drive()
    motor.set_mode(mode)
    bus.cycles()
    assert bus.on() and bus.sent()[0] == round(ACTUAL * 10)


def test_target_set_before_the_mode_is_kept():
    bus, motor = drive()
    motor.set_position(90)
    motor.set_mode(Mode.POSITION)
    bus.cycles()
    assert bus.on() and bus.sent()[0] == 900


def test_held_when_asked():
    bus, motor = drive(auto_enable=False)
    motor.set_mode(Mode.TORQUE)
    bus.cycles()
    assert not bus.on()
    motor.enable()
    bus.cycles()
    assert bus.on()
    motor.stop()
    motor.set_mode(Mode.TORQUE)
    bus.cycles()
    assert not bus.on()

    bus, motor = drive()
    motor.set_controlword(0x0006)      # a manual controlword is never overruled
    motor.set_mode(Mode.TORQUE)
    bus.cycles()
    assert not bus.on()


def test_stop_and_reconnect_do_not_switch_on():
    bus, motor = drive()
    motor.set_mode(Mode.STOP)
    bus.cycles()
    assert not bus.on()
    motor.on_reconnect(bus.master)
    motor.set_mode(Mode.TORQUE)
    bus.cycles()
    assert not bus.on()
