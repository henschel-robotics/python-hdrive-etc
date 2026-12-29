"""
HDrive EtherCAT SDK — EtherCAT Bus Manager (thin wrapper)
==========================================================

Re-exports :class:`~ethercat_master.EtherCATBus` from the generic
``ethercat_master`` package so that existing ``hdrive_etc`` imports
continue to work unchanged.

All generic EtherCAT bus logic lives in the ``ethercat_master`` package.
This module provides backward compatibility and allows CAP_NET_RAW
(file capabilities on ``python3-ethercat``) instead of requiring root.
"""

import os
import socket
import struct
import threading
import time
from contextlib import nullcontext

import ethercat_master.bus as _upstream_bus_mod
import ethercat_master.pdo as _upstream_pdo_mod
import ethercat_master.slave as _upstream_slave_mod
from ethercat_master.bus import EtherCATBus as _UpstreamBus, _state_name  # noqa: F401

__all__ = ["EtherCATBus", "linux_has_raw_socket_cap"]


def _read_assignment(slave, assign_index):
    try:
        count = slave.sdo_read(assign_index, 0, 1)[0]
        return [struct.unpack("<H", slave.sdo_read(assign_index, sub, 2))[0] for sub in range(1, count + 1)]
    except Exception:
        return None


def _verified_pdo_mapping(_inner):
    """Wrap ethercat_master's configure_pdo_mapping: read 0x1C12 / 0x1C13 back, rewrite per subindex on a mismatch.

    The upstream writer tries Complete Access first and counts an acknowledged write as done. An EL3314
    (rev. with channel PDOs 0x1A00…0x1A03) acknowledges it and keeps 0x1C13 empty: AL 0x001E "Invalid input
    configuration", bus stuck in PRE-OP. Per-subindex writes stick on that terminal.
    """
    def configure_pdo_mapping(slave, rx_pdo=None, tx_pdo=None, use_defaults=False):
        _inner(slave, rx_pdo=rx_pdo, tx_pdo=tx_pdo, use_defaults=use_defaults)
        name = getattr(slave, "name", "?")
        if isinstance(name, bytes):
            name = name.decode("utf-8", errors="replace")
        for assign_index, want in ((0x1C12, rx_pdo), (0x1C13, tx_pdo)):
            if not want:
                continue
            have = _read_assignment(slave, assign_index)
            if have is None or have == list(want):
                continue
            want = [p for p in want if _upstream_pdo_mod.pdo_mapping_exists(slave, p)]  # the inner call skips these too
            if not want or have == want:
                continue
            try:
                slave.sdo_write(assign_index, 0, b"\x00")
                for sub, pdo in enumerate(want, start=1):
                    slave.sdo_write(assign_index, sub, struct.pack("<H", pdo))
                slave.sdo_write(assign_index, 0, struct.pack("<B", len(want)))
            except Exception as exc:
                print(f"[PDO] {name}: 0x{assign_index:04X} rewrite failed: {exc}")
                continue
            print(f"[PDO] {name}: 0x{assign_index:04X} read back {[f'0x{p:04X}' for p in have]} after Complete Access, "
                  f"rewritten per subindex {[f'0x{p:04X}' for p in want]}")
    configure_pdo_mapping._hdrive_verified = True
    return configure_pdo_mapping


if not getattr(_upstream_pdo_mod.configure_pdo_mapping, "_hdrive_verified", False):
    _verified = _verified_pdo_mapping(_upstream_pdo_mod.configure_pdo_mapping)
    for _mod in (_upstream_pdo_mod, _upstream_bus_mod, _upstream_slave_mod):
        _mod.configure_pdo_mapping = _verified

_CAP_NET_RAW = 13


def linux_has_raw_socket_cap() -> bool:
    """True if this process can open EtherCAT (root or effective CAP_NET_RAW)."""
    if os.name == "nt":
        return True
    if os.geteuid() == 0:
        return True
    try:
        with open("/proc/self/status", encoding="utf-8") as fh:
            for line in fh:
                if line.startswith("CapEff:"):
                    return bool(int(line.split()[1], 16) & (1 << _CAP_NET_RAW))
    except (OSError, ValueError):
        pass
    return False


_PACKET_OUTGOING = 4
_DL_STATUS = 0x0110


def _aprd_u16(sock, src: bytes, slave_index: int, ado: int, idx: int):
    """Auto-increment read of one 16-bit ESC register. None if that slave does not answer."""
    adp = (-int(slave_index)) & 0xFFFF
    datagram = struct.pack("<BBHHHH", 0x01, idx & 0xFF, adp, ado, 2, 0) + b"\x00\x00" + struct.pack("<H", 0)
    frame = b"\xff" * 6 + src + struct.pack(">H", 0x88A4) + struct.pack("<H", len(datagram) | (1 << 12)) + datagram
    sock.send(frame)
    marker = bytes((0x01, idx & 0xFF))
    deadline = time.monotonic() + 0.08
    while time.monotonic() < deadline:
        try:
            pkt, addr = sock.recvfrom(2048)
        except TimeoutError:
            return None
        if len(addr) >= 3 and addr[2] == _PACKET_OUTGOING:
            continue
        at = pkt.find(marker)
        if at < 0 or at + 14 > len(pkt):
            continue
        length = struct.unpack_from("<H", pkt, at + 6)[0] & 0x07FF
        data_at = at + 10
        if length < 2 or data_at + length + 2 > len(pkt):
            continue
        wkc = struct.unpack_from("<H", pkt, data_at + length)[0]
        if wkc == 0:
            continue
        return struct.unpack_from("<H", pkt, data_at)[0]
    return None


def read_port_links(ifname: str, slave_count: int) -> list:
    """Physical link on each slave. ESC port 0 is IN, port 1 is OUT.

    Each item is ``{"index", "in_link", "out_link"}``. Missing replies leave
    the two flags as ``None``.
    """
    slave_count = max(0, min(int(slave_count), 16))
    if slave_count <= 0:
        return []
    mac = open(f"/sys/class/net/{ifname}/address", encoding="ascii").read().strip()
    src = bytes.fromhex(mac.replace(":", ""))
    sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x88A4))
    rows = []
    try:
        sock.bind((ifname, 0))
        sock.settimeout(0.02)
        for index in range(slave_count):
            dl = _aprd_u16(sock, src, index, _DL_STATUS, 0xA0 + index)
            if dl is None:
                rows.append({"index": index, "in_link": None, "out_link": None})
                continue
            rows.append({
                "index": index,
                "in_link": bool((dl >> 4) & 1),
                "out_link": bool((dl >> 5) & 1),
            })
    finally:
        sock.close()
    return rows


def _log_port_link(ifname: str, slave_count: int) -> None:
    """Log IN/OUT link for every slave found on the wire."""
    try:
        rows = read_port_links(ifname, slave_count)
    except OSError as exc:
        print(f"[BUS] port link read failed: {exc}")
        return
    if not rows:
        return
    parts = []
    for row in rows:
        inn = "?" if row["in_link"] is None else int(row["in_link"])
        out = "?" if row["out_link"] is None else int(row["out_link"])
        parts.append(f"slave {row['index']} IN={inn} OUT={out}")
    print("[BUS] " + "  ".join(parts))


def repair_broken_pdo_assignment(slave) -> None:
    """Zero 0x1C12 / 0x1C13 when its count names subindices that do not exist.

    A Beckhoff EL3172 has a dummy 0x1600 mapping but no outputs. Writing an
    HDrive RxPDO list to it leaves 0x1C12:00 = 1 without a subindex 1, and the
    terminal then refuses SAFE-OP. The upstream sanitizer skips this case
    because it only looks at entries it can read.
    """
    name = getattr(slave, "name", "?")
    if isinstance(name, bytes):
        name = name.decode("utf-8", errors="replace")
    for assign_index in (0x1C12, 0x1C13):
        try:
            count = slave.sdo_read(assign_index, 0, 1)[0]
        except Exception:
            continue
        broken = False
        for sub in range(1, count + 1):
            try:
                slave.sdo_read(assign_index, sub, 2)
            except Exception:
                broken = True
                break
        if not broken:
            continue
        try:
            slave.sdo_write(assign_index, 0, b"\x00")
            print(f"[PDO] {name}: 0x{assign_index:04X} count {count} named missing subindices, reset to 0")
        except Exception as exc:
            print(f"[PDO] {name}: could not reset 0x{assign_index:04X}: {exc}")


def keep_outputs(master):
    """Put the newest outputs into the process image right before every frame.

    The frames are sent and received by one thread, the outputs are written by others. The answer of an LRW
    frame carries the outputs too, so receive_processdata() puts the old ones back when a new command was
    written while the frame was under way. With equal cycle times that repeats every cycle: measured
    2026-12-26, commands reached the drive up to 1 s late, a short fault reset or stop not at all.
    A new master (reconnect) starts empty, so no old command survives.
    """
    image = {}
    send = master.send_processdata

    def send_processdata(*args, **kwargs):
        slaves = master.slaves
        for index, data in list(image.items()):
            slaves[index].output = data
        return send(*args, **kwargs)

    master.tx_image = image
    master.send_processdata = send_processdata


def write_output(master, index, data):
    """Set the output process data of a slave so that it stays set, see keep_outputs()."""
    image = getattr(master, "tx_image", None)
    if image is not None:
        image[index] = data
    master.slaves[index].output = data


class EtherCATBus(_UpstreamBus):
    """Upstream bus, but CAP_NET_RAW is enough — no sudo required.

    ``close()`` also waits for a running mailbox call. Upstream takes ``reconnect_lock`` only for a
    reconnect; an SDO on a master that ``close()`` has just freed is a segfault in native code.
    """

    def __init__(self, *args, **kwargs):
        self._closing = threading.Event()
        self._close_lock = threading.RLock()
        super().__init__(*args, **kwargs)

    def mailbox_ready(self, master) -> bool:
        """True while *master* may take mailbox calls. Check it with ``reconnect_lock`` held."""
        return (master is not None and self.master is master
                and not self._closing.is_set() and not self._reconnecting.is_set())

    def close(self):
        with self._close_lock:
            self._closing.set()  # new mailbox calls are refused from here on
            if self._check_stop:
                self._check_stop.set()  # ends the retry loop of a running reconnect
            # Wait for the call in flight. The lock is not kept: upstream joins threads that may need it.
            with self.reconnect_lock if self.reconnect_lock is not None else nullcontext():
                pass
            self._join_thread(self._check_stop, self._check_thread)
            if self._reconnecting.is_set() and not (self._check_thread and self._check_thread.is_alive()):
                self.master = None  # the reconnect has closed it; closing twice could hit a reused socket
            super().close()

    def _open_master(self, adapter_name):
        super()._open_master(adapter_name)
        keep_outputs(self.master)

    def _configure_pdos(self):
        for slave in self.master.slaves:
            repair_broken_pdo_assignment(slave)
        super()._configure_pdos()

    def open(self):
        if os.name != "nt" and not linux_has_raw_socket_cap():
            raise PermissionError(
                "EtherCAT requires CAP_NET_RAW (or root). "
                "Run the program with sudo or give the Python interpreter this capability."
            )
        self._closing.clear()
        adapter = self._resolve_adapter(self.adapter)
        print(f"[BUS] Connecting to: {adapter.name}")
        if hasattr(self, "_open_master"):
            self._open_master(adapter.name)
            print(f"[BUS] Found {len(self.master.slaves)} EtherCAT slave(s)")
            _log_port_link(adapter.name, len(self.master.slaves))
            self._bring_up(start_threads=True)
            return
        return super().open()
