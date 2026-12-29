"""Decoding of the process data: packed supply voltages, no mix of two frames."""
import struct
import threading
from types import SimpleNamespace

import pytest

from hdrive_etc.motor import HDriveETC
from hdrive_etc.protocol import apply_webui_debug_fields, unpack_supply_volts


def _packed(vp_mv, vs_mv):
    return struct.unpack("<f", struct.pack("<I", vp_mv << 16 | vs_mv))[0]


@pytest.mark.parametrize("vp, vs", [(23976, 24009), (48100, 24030), (47294, 23660), (0, 24000), (53300, 0)])
def test_packed_supplies(vp, vs):
    got = unpack_supply_volts(_packed(vp, vs))
    assert got == pytest.approx((vp / 1000, vs / 1000))


def test_plain_volts_of_the_infineon_drive():
    assert unpack_supply_volts(24.5) == (24.5, None)


def test_status_shows_the_motor_supply():
    dbg = [0.0] * 16
    dbg[10] = _packed(48100, 24030)
    result = {"debug_values": dbg}
    apply_webui_debug_fields(result)
    assert result["voltage_v"] == pytest.approx(48.1)
    assert result["voltage_logic_v"] == pytest.approx(24.03)


def test_mixed_frame_is_read_again():
    """The first copy holds the start of an old and the rest of a new frame."""
    new = struct.pack("<ii hH b B B B H", 1000, 60, 5, 0x237, 8, 0, 0, 0, 0)
    mixed = struct.pack("<i", 500) + new[4:]
    reads = [mixed, new, new]

    class Slave:
        output = b""

        @property
        def input(self):
            return reads.pop(0) if len(reads) > 1 else reads[0]

    motor = HDriveETC(slave_index=0)
    motor.pdo_update(SimpleNamespace(slaves=[Slave()]), threading.Event())
    assert motor.get_position() == pytest.approx(100.0)
