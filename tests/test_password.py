"""The special commands of 0x6637 need the password in 0x66F8 (no hardware needed)."""

import struct

import pytest

from types import SimpleNamespace

from hdrive_etc.motor import HDriveETC, _GuardedSlave


class FakeDrive:
    """0x6637 / 0x66F8 as in the firmware. has_password=False: firmware without 0x66F8."""

    def __init__(self, has_password=True):
        self.has_password = has_password
        self.unlocked = not has_password
        self.commands = []
        self.writes = []

    def sdo_write(self, index, sub, data, ca=False):
        self.writes.append(index)
        if index == 0x66F8:
            if not self.has_password:
                raise RuntimeError("object does not exist")
            self.unlocked = data.rstrip(b"\x00") == b"1291"
        elif index == 0x6637:
            if len(data) != 1:
                raise RuntimeError("parameter length")
            if data[0] not in (0, 1, 2, 3, 4, 100) and not self.unlocked:
                raise RuntimeError("locked")
            self.commands.append(data[0])


def guarded(drive):
    return _GuardedSlave(drive, lambda: True)


@pytest.mark.parametrize("code", [1, 2, 3, 4, 100])
def test_public_commands_send_no_password(code):
    drive = FakeDrive()
    guarded(drive).sdo_write(0x6637, 0, bytes([code]))
    assert drive.commands == [code]
    assert drive.writes == [0x6637]


@pytest.mark.parametrize("code", [5, 50, 61, 182])
def test_special_commands_send_the_password_first(code):
    drive = FakeDrive()
    guarded(drive).sdo_write(0x6637, 0, bytes([code]))
    assert drive.commands == [code]
    assert drive.writes == [0x66F8, 0x6637]


def test_drive_restart_between_two_commands():
    drive = FakeDrive()
    slave = guarded(drive)
    slave.sdo_write(0x6637, 0, b"\x3d")
    drive.unlocked = False
    slave.sdo_write(0x6637, 0, b"\x3d")
    assert drive.commands == [61, 61]


def test_old_firmware_without_password_object():
    drive = FakeDrive(has_password=False)
    guarded(drive).sdo_write(0x6637, 0, b"\x3d")
    assert drive.commands == [61]


def test_other_objects_send_no_password():
    drive = FakeDrive()
    guarded(drive).sdo_write(0x6072, 0, struct.pack("<H", 600))
    assert drive.writes == [0x6072]


@pytest.mark.parametrize("mode, writes", [(-99, [0x66F8]), (-98, [0x66F8]), (-97, [0x66F8]), (-15, []), (0, []), (1, []), (9, [])])
def test_calibration_modes_send_the_password(monkeypatch, mode, writes):
    drive = FakeDrive()
    motor = HDriveETC(slave_index=0)
    monkeypatch.setattr(motor, "_get_master", lambda: SimpleNamespace(slaves=[drive]))
    motor.set_mode(mode)
    assert drive.writes == writes
    assert motor._target_mode == mode


def test_calibration_mode_with_old_firmware(monkeypatch):
    drive = FakeDrive(has_password=False)
    motor = HDriveETC(slave_index=0)
    monkeypatch.setattr(motor, "_get_master", lambda: SimpleNamespace(slaves=[drive]))
    motor.set_mode(-99)
    assert motor._target_mode == -99
