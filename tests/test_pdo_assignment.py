"""The check of 0x1C12 / 0x1C13 after the PDO assignment (no hardware needed)."""

import struct

import pytest

from hdrive_etc import bus


class Slave:
    """Objects as {(index, sub): bytes}. *keeps_ca*: Complete Access works, else it is acknowledged and ignored (EL3314)."""

    name = "HDrive-ETC"

    def __init__(self, pdos, keeps_ca):
        self.od = {(p, 0): b"\x01" for p in pdos} | {(p, 1): b"\x20\x00\x64\x60" for p in pdos} | {(0x1C12, 0): b"\x00", (0x1C13, 0): b"\x00"}
        self.keeps_ca, self.rewrites = keeps_ca, 0

    def sdo_read(self, index, sub, size=0, *_):
        if (index, sub) not in self.od:
            raise RuntimeError("The object does not exist in the object directory")
        return self.od[(index, sub)]

    def sdo_write(self, index, sub, data, *_):
        self.od[(index, sub)] = data
        self.rewrites += 1

    def assigned(self, index):
        return [struct.unpack("<H", self.od[(index, k)])[0] for k in range(1, self.od[(index, 0)][0] + 1)]


def inner(slave, rx_pdo=None, tx_pdo=None, use_defaults=False):
    """ethercat_master: leaves out what the drive does not have."""
    if slave.keeps_ca:
        for index, pdos in ((0x1C12, rx_pdo), (0x1C13, tx_pdo)):
            have = [p for p in pdos if (p, 0) in slave.od]
            slave.od[(index, 0)] = bytes([len(have)])
            slave.od.update({(index, k): struct.pack("<H", p) for k, p in enumerate(have, 1)})


INFINEON = (0x1600, 0x1605, 0x1A00, 0x1A05, 0x1A06)


@pytest.mark.parametrize("keeps_ca", [True, False])
@pytest.mark.parametrize("pdos, tx", [(INFINEON, [0x1A00, 0x1A06, 0x1A05]), ((*INFINEON, 0x1A07), [0x1A00, 0x1A06, 0x1A07, 0x1A05])])
def test_only_what_the_drive_has(keeps_ca, pdos, tx):
    slave = Slave(pdos, keeps_ca)
    bus._verified_pdo_mapping(inner)(slave, rx_pdo=[0x1600, 0x1605], tx_pdo=[0x1A00, 0x1A06, 0x1A07, 0x1A05])
    assert slave.assigned(0x1C12) == [0x1600, 0x1605] and slave.assigned(0x1C13) == tx  # 0x1A07 exists on the ETC2 only
    assert bool(slave.rewrites) is not keeps_ca
