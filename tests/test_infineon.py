"""Infineon drives in the web GUI: recognised by name, only what their firmware has (no hardware needed)."""

import struct
import threading
import time
from types import SimpleNamespace

import pytest

from hdrive_etc import infineon
from hdrive_etc import webserver as ws
from hdrive_etc.exceptions import CommunicationError
from hdrive_etc.scope import ScopeRing


@pytest.mark.parametrize("name, stm32_objects, expected", [
    ("HDrive17-ETC", False, "infineon"),
    ("HDrive23-ETC", False, "infineon"),
    ("HDrive17-ETC2", False, "stm32"),
    ("HDrive17-ETC", True, "stm32"),     # early STM32 firmware without the 2
    ("", False, "stm32"),                # name not readable: nothing is taken away
    ("EL3172", False, "stm32"),
])
def test_generation(name, stm32_objects, expected):
    assert infineon.generation(name, lambda i, s: stm32_objects) == expected


def test_blocked_paths():
    for path in ("/api/ripple_settings", "/api/lab_knob", "/api/homing", "/api/autotune", "/api/autotune/start", "/api/drive-name", "/api/param-integrity"):
        assert infineon.blocked(path), path
    for path in ("/api/connect", "/api/calibrate", "/api/coe-store", "/api/factory-reset", "/api/reset-fault", "/api/sdo", "/api/run_bode_plot",
                 "/api/run_step_response", "/api/firmware-update", "/writeTicket"):
        assert not infineon.blocked(path), path
    assert infineon.blocked("/api/more/start", ("/api/more",)) and not infineon.blocked("/api/more/start")


def test_serial_number_command_is_refused():
    for value in (0, 1, 2, 3, 4, 100):
        infineon.check_write(0x6637, value)
    for value in (19, 61, 70, 182):
        with pytest.raises(ValueError):
            infineon.check_write(0x6637, value)
    infineon.check_write(0x6072, 182)


class Drive:
    """Infineon drive as the calibration sees it."""

    def __init__(self):
        self.mode, self.shown, self.link, self._motor_pdo_n, self.sent = 0, 0, True, 0, []
        self.alive = True
        threading.Thread(target=self._pdo, daemon=True).start()

    def _pdo(self):
        while self.alive:
            if self.link:
                self._motor_pdo_n += 1
                self.shown = self.mode
            time.sleep(0.002)

    def set_mode(self, mode):
        self.mode = mode
        self.sent.append(mode)

    def stop(self):
        self.set_mode(0)

    def set_controlword(self, cw):
        self.cw = cw

    def clear_controlword(self):
        self.cw = None

    def get_status(self):
        return {"mode_display": self.shown & 0xFF}


@pytest.fixture
def drive(monkeypatch):
    monkeypatch.setattr(infineon.Calibration, "START_S", 0.6)
    d = Drive()
    yield d
    d.alive = False


def _wait_mode(drive, mode):
    end = time.monotonic() + 2
    while drive.shown != mode and time.monotonic() < end:
        time.sleep(0.005)
    assert drive.shown == mode


def test_calibration_ends_with_restart_and_stop_target(drive):
    cal = infineon.Calibration(drive, lambda: drive.link).start()
    _wait_mode(drive, -99)
    time.sleep(0.05)
    assert cal.running
    drive.link = False
    cal.join(2)
    assert cal.state == "done"
    assert drive.mode == 0 and drive.cw == 0x0006   # -99 must not be sent to the restarted drive
    assert not cal.incomplete


def test_short_glitch_does_not_end_the_calibration(drive):
    cal = infineon.Calibration(drive, lambda: drive.link).start()
    _wait_mode(drive, -99)
    time.sleep(0.05)
    drive.link = False
    time.sleep(0.06)
    drive.link = True
    time.sleep(0.3)
    assert cal.running
    drive.stop()
    cal.join(2)


def test_stopped_calibration_is_incomplete(drive):
    cal = infineon.Calibration(drive, lambda: drive.link).start()
    _wait_mode(drive, -99)
    time.sleep(0.05)
    drive.stop()
    cal.join(2)
    assert cal.state == "error" and cal.incomplete


def test_drive_that_does_not_start(drive):
    drive.link = True
    drive.set_mode = lambda mode: None
    cal = infineon.Calibration(drive, lambda: drive.link).start()
    cal.join(3)
    assert cal.state == "error" and not cal.incomplete


@pytest.fixture
def bridge(drive):
    b = ws.MotorBridge()
    b._connected, b._generation, b.motor = True, infineon.INFINEON, drive
    b._bus = SimpleNamespace(connected=True, _actual_wkc=3, master=SimpleNamespace(expected_wkc=3))
    return b


def test_modes_of_the_infineon(bridge, drive):
    drive._target_velocity = 100
    for value, mode in ((128, ws.Mode.TORQUE), (129, ws.Mode.PROFILE_POSITION), (130, ws.Mode.VELOCITY), (133, ws.Mode.POSITION), (135, ws.Mode.PROFILE_VELOCITY), (17, 17)):
        bridge._handle_mode_switch(0, value)
        assert drive.mode == mode, value
    sent = len(drive.sent)
    for value in (140, 7, 99):    # torque with speed limit exists on the ETC2 only
        with pytest.raises(CommunicationError):
            bridge._handle_mode_switch(0, value)
    assert len(drive.sent) == sent
    bridge._handle_mode_switch(0, 0)
    assert drive.mode == 0


def test_ranges():
    for index, sub, good, bad in ((0x6083, 0, 1000000, 1000001), (0x607F, 0, 24000, 0), (0x6072, 0, 3000, 3001), (0x6640, 1, 1000, 0)):
        infineon.check_write(index, good, sub)
        with pytest.raises(ValueError):
            infineon.check_write(index, bad, sub)


def test_firmware_file_of_the_other_drive_is_refused(bridge, monkeypatch):
    sent = []
    monkeypatch.setattr(ws.HDriveETC, "update_firmware_foe", lambda **kw: sent.append(kw))
    monkeypatch.setattr(bridge, "disconnect", lambda: None)
    plain = lambda reset: (0x20000000).to_bytes(4, "little") + reset.to_bytes(4, "little") + bytes(64)
    assert infineon.image_generation(plain(0x0802_0201)) == infineon.INFINEON
    assert infineon.image_generation(b"HENC" + bytes(64)) == infineon.image_generation(plain(0x0800_8201)) == infineon.STM32
    assert infineon.image_generation(b"") is None
    for data in (b"HENC" + bytes(64), plain(0x0800_8201)):
        with pytest.raises(CommunicationError):
            bridge.firmware_update(data)
    assert not sent
    bridge.firmware_update(plain(0x0802_0201))
    assert len(sent) == 1
    bridge._generation = infineon.STM32
    with pytest.raises(CommunicationError):
        bridge.firmware_update(plain(0x0802_0201))


def test_config_file(bridge, monkeypatch):
    written = []
    monkeypatch.setattr(bridge, "write_object", lambda *a: written.append(a))
    objects = [{"index": 0x1000, "value": 1}, {"index": 0x99, "value": 128}, {"index": 0x6640, "sub": 1, "value": 800}]
    assert bridge.import_config({"device": "HDrive17-ETC", "objects": objects}) == 1
    assert written == [(0x6640, 1, 800)]            # nothing read-only, no mode button
    with pytest.raises(CommunicationError):
        bridge.import_config({"device": "HDrive17-ETC2", "objects": objects})


@pytest.mark.parametrize("gen, asked, used", [(infineon.INFINEON, 900, 300), (infineon.INFINEON, 200, 200), (infineon.STM32, 900, 900)])
def test_torque_limit_of_a_test(monkeypatch, gen, asked, used):
    writes = []
    motor = SimpleNamespace(read_sdo=lambda *a, **k: 300, write_sdo=lambda i, s, v, **k: writes.append((i, v)), trigger_parameter_calculation=lambda: writes.append("calc"))
    monkeypatch.setattr(ws, "motor_bridge", SimpleNamespace(is_infineon=gen == infineon.INFINEON))
    with pytest.raises(RuntimeError), ws._InfineonTorqueLimit(motor, {"torque_limit": asked}) as params:
        assert params["torque_limit"] == used
        raise RuntimeError("test failed")
    assert writes == ([(0x6072, 300), "calc"] if gen == infineon.INFINEON else [])


def test_no_store_after_a_stopped_calibration(bridge, drive):
    bridge.check_infineon_store()
    bridge.start_infineon_calibration()
    _wait_mode(drive, -99)
    time.sleep(0.05)
    with pytest.raises(CommunicationError):
        bridge.check_infineon_store()               # running
    with pytest.raises(CommunicationError):
        bridge.start_infineon_calibration()
    drive.stop()
    bridge._infineon_calibration.join(2)
    with pytest.raises(CommunicationError):
        bridge.check_infineon_store()               # half-finished values in RAM
    bridge.infineon_calibration_status()
    with pytest.raises(CommunicationError):
        bridge.check_infineon_store()


def test_stm32_is_not_restricted(bridge, drive):
    bridge._generation = infineon.STM32
    assert not bridge.is_infineon
    bridge._handle_mode_switch(0, 130)
    assert drive.mode == ws.Mode.VELOCITY


def test_displayed_position_includes_the_zero_offset(bridge):
    """Debug slot [1] of the Infineon firmware is without the zero offset, 0x6064 is the position."""
    dbg = [0.0] * 16
    dbg[0], dbg[1], dbg[2] = 1000.0, 59.8, 0.0
    status = {"position": -0.2, "velocity": 0, "torque": 0, "status": 0x0221, "mode_display": 0, "debug_values": dbg}
    bridge.motor.get_status = lambda: status
    assert struct.unpack("<28f", bridge.get_binary_telemetry())[1] == pytest.approx(-0.2)
    bridge._generation = infineon.STM32
    assert struct.unpack("<28f", bridge.get_binary_telemetry())[1] == pytest.approx(59.8)
    ring = ScopeRing()
    for raw, expected in ((True, 59.8), (False, -0.2)):
        ring.raw_position = raw
        assert ring._slow_fields(status, 4)[2] == pytest.approx(expected)
