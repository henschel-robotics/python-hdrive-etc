"""The inertia test uses the speed of the process data, whose unit is the same in every firmware."""

from types import SimpleNamespace

import pytest

pytest.importorskip("numpy")
from hdrive_etc import webserver as ws  # noqa: E402


@pytest.mark.parametrize("debug_speed", [3600.0, 600.0])  # deg/s (2.2.1, ETC2) or rpm (2.2.0)
def test_speed_in_rpm(debug_speed):
    mod = ws._import_test("test_inertia_identification")
    test = mod.InertiaIdentificationTest(ws.HDriveETC(slave_index=0, bus=SimpleNamespace(register_slave=lambda motor: None)), output_file="")
    debug = [5000.0, 12.5, debug_speed, 0, 0, 1, 200.0] + [0.0] * 9
    t_us, pos, rpm, torque = test._extract_sample({"position": 12.4, "velocity": 3600, "debug_values": debug}, 200)
    assert (t_us, pos, rpm, torque) == (5000.0, 12.5, 600.0, 200.0)
