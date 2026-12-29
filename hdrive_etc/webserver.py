"""
HDrive EtherCAT Web Server
~~~~~~~~~~~~~~~~~~~~~~~~~~

Web interface for the HDrive servo motor over EtherCAT.

Usage::

    hdrive-web
    hdrive-web --port 8081
    hdrive-web --adapter "\\Device\\NPF_{...}" --slave 0

Then open http://localhost:8081 in your browser.
"""

from __future__ import annotations

import argparse
import json
import math
import cmath
import os
import re
import socket
import struct
import sys
import threading
import time
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlparse, parse_qs

try:
    from . import EtherCATBus, HDriveETC, Mode, __version__
    from .bus import linux_has_raw_socket_cap, read_port_links
    from .bus_config import sync_pdo_topology
    from . import autotune, extension, infineon
    from .coe_dictionary import (
        format_value, load_catalog, lookup as coe_lookup,
        pack_sdo, parse_write_value, unpack_sdo,
    )
    from .exceptions import CommunicationError
    from .scope import RECORD_SIZE as _SCOPE_RECORD_SIZE, CHANNELS as _SCOPE_CHANNELS, records_to_csv
    from .protocol import (
        ERROR_CODES, error_message, WEBUI_DEBUG_MODE, WEBUI_DEBUG_OUTPUTS,
        WEBUI_DEBUG_OUTPUTS_TUNING, CALIB_DEBUG_MODE, CALIB_DEBUG_SENTINEL,
        TORQUE_RIPPLE_LUT_N,
        decode_coe_visible_string,
        decode_torque_ripple_lut_word, encode_torque_ripple_lut_http,
        is_calib_debug_pdo, is_calibration_cia_mode, sdo_read_visible_string,
    )
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from hdrive_etc import EtherCATBus, HDriveETC, Mode, __version__
    from hdrive_etc.bus import linux_has_raw_socket_cap, read_port_links
    from hdrive_etc.bus_config import sync_pdo_topology
    from hdrive_etc import autotune, extension, infineon
    from hdrive_etc.coe_dictionary import (
        format_value, load_catalog, lookup as coe_lookup,
        pack_sdo, parse_write_value, unpack_sdo,
    )
    from hdrive_etc.exceptions import CommunicationError
    from hdrive_etc.scope import RECORD_SIZE as _SCOPE_RECORD_SIZE, CHANNELS as _SCOPE_CHANNELS, records_to_csv
    from hdrive_etc.protocol import (
        ERROR_CODES, error_message, WEBUI_DEBUG_MODE, WEBUI_DEBUG_OUTPUTS,
        WEBUI_DEBUG_OUTPUTS_TUNING, CALIB_DEBUG_MODE, CALIB_DEBUG_SENTINEL,
        TORQUE_RIPPLE_LUT_N,
        decode_coe_visible_string,
        decode_torque_ripple_lut_word, encode_torque_ripple_lut_http,
        is_calib_debug_pdo, is_calibration_cia_mode, sdo_read_visible_string,
    )

# ---------------------------------------------------------------------------
# Telemetry stream — backend captures at the PDO cycle; GUI is throttled
# ---------------------------------------------------------------------------

_UI_HZ = 30.0
_UI_PERIOD_S = 1.0 / _UI_HZ

# Full-rate scope stream (every PDO sample, see scope.py): batch period and
# the largest batch written at once while a client catches up on backlog.
_SCOPE_PERIOD_S = 0.025
_SCOPE_BATCH_MAX = 16384
_SCOPE_BACKLOG_MAX_S = 120.0

_PKG_DIR = Path(__file__).parent.resolve()
_WEBGUI_DIR = _PKG_DIR / "webgui"
_TEST_SCRIPTS_DIR = _PKG_DIR / "test_scripts"

_USER_DIR = Path.home() / ".hdrive-etc"  # settings of an installed package

# Position-sensor calibration LUT (compact EEPROM table + 200-pt capture).
_CALIB_LUT_N = 50
_CALIB_CAPTURE_N = 200
_CALIB_INC14_PER_REV = 16384.0  # PositionSensor::ENC_RESOLUTION_14BIT
_CALIB_LUT_VERSION = 1  # must match stm32 CalibrationLutHeader / CALIBRATION_LUT_VERSION


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) — same as firmware LUT header."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def crc16_calib_lut(values) -> int:
    """CRC of the compact 50×int8 LUT, matching Eeprom::crc16CalibrationLut."""
    out = bytearray()
    for v in values:
        i = int(round(float(v)))
        if i < -128:
            i = -128
        elif i > 127:
            i = 127
        out.append(i & 0xFF)
    return crc16_ccitt_false(bytes(out))

# ---------------------------------------------------------------------------
# Network config persistence (stored in ethercat_config.json → "network" key)
# ---------------------------------------------------------------------------


def _find_pdo_config():
    candidates = [
        _PKG_DIR / "ethercat_config.json",
        _PKG_DIR.parent / "ethercat_config.json",
        _USER_DIR / "ethercat_config.json",
    ]
    for p in candidates:
        if p.exists():
            return str(p)
    return None


def _new_pdo_config() -> str:
    """Create the bus configuration: in a source checkout next to the package, else in the home folder."""
    checkout = (_PKG_DIR.parent / "pyproject.toml").exists()
    path = (_PKG_DIR.parent if checkout else _USER_DIR) / "ethercat_config.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('{"network": {}, "default": {}, "slaves": {}}\n', encoding="utf-8")
    return str(path)


def _load_net_config(pdo_config_path: str | None) -> dict:
    defaults = {"adapter": None, "slave": 0, "cycle_ms": 0.2}
    try:
        if pdo_config_path and Path(pdo_config_path).exists():
            raw = json.loads(Path(pdo_config_path).read_text(encoding="utf-8"))
            net = raw.get("network", {})
            if "adapter" in net:
                defaults["adapter"] = net["adapter"]
            if "slave" in net:
                defaults["slave"] = int(net["slave"])
            if "cycle_ms" in net:
                defaults["cycle_ms"] = float(net["cycle_ms"])
    except Exception:
        pass
    return defaults


def _save_net_config(pdo_config_path: str | None, adapter: str | None,
                     slave: int, cycle_ms: float):
    if not pdo_config_path:
        return
    try:
        p = Path(pdo_config_path)
        existing = {}
        if p.exists():
            existing = json.loads(p.read_text(encoding="utf-8"))
        existing["network"] = {"adapter": adapter, "slave": slave, "cycle_ms": cycle_ms}
        p.write_text(json.dumps(existing, indent=2) + "\n", encoding="utf-8")
    except Exception as exc:
        print(f"[WARN] Could not save net config: {exc}")


# ---------------------------------------------------------------------------
# Motor Bridge
# ---------------------------------------------------------------------------


def _telemetry_dbg16(status: dict) -> tuple[float, ...]:
    """16-float legacy debug vector for the web GUI binary packet.

    When PDO **0x1A05** is mapped, ``status["debug_values"]`` is unpacked from
    the slave input and returned as-is.

    If only **0x1A00** is present (common minimal ``ethercat_config.json``),
    ``decode_rx_pdo`` does not emit ``debug_values``; we then synthesize the
    slots that the GUI expects from the CiA snapshot (position, velocity,
    torque, mode) so graphs and live fields are not all zeros while the
    statusword still updates.
    """
    raw = status.get("debug_values")
    if raw is not None:
        try:
            seq = tuple(float(x) for x in raw[:16])
            if len(seq) == 16:
                return seq
        except (TypeError, ValueError):
            pass

    pos = float(status.get("position", 0.0))
    vel = float(status.get("velocity", 0.0))
    trq = float(status.get("torque", 0.0))
    mode = float(status.get("mode_display", 0) or 0)
    dbg = [0.0] * 16
    dbg[0] = time.perf_counter() * 1e6  # μs — time axis for live graph
    dbg[1] = pos
    dbg[2] = vel
    dbg[10] = trq * 10.0  # packet uses dbg[10] * 0.1 → actual torque
    dbg[11] = mode
    return tuple(dbg)


class MotorBridge:
    """Thread-safe bridge between the web server and the HDriveETC motor."""

    def __init__(self, adapter=None, slave_index=0, cycle_time_ms=10,
                 pdo_config_path=None):
        self._adapter = adapter
        self._slave_index = slave_index
        self._cycle_time_ms = cycle_time_ms
        self._pdo_config_path = pdo_config_path
        self.motor = None
        self._motors = {}
        self._axes = []
        self._bus = None
        self._port_stop = threading.Event()
        self._port_thread = None
        self._port_logged = None
        self._port_rows = {}
        self._tmax_6072 = 0
        self._lock = threading.Lock()
        self._conn_lock = threading.RLock()  # one connect / disconnect at a time
        self._object_cache = {}
        # Last RunoutLab knob values sent via /api/lab_knob (RAM in the drive, so only valid
        # until its next reset; the drive has no readback slot left for every knob).
        self.lab_knobs = {}
        self._connected = False
        self._calibrating = False
        self._calib_seen_active = False
        # The finished state of the previous run stays in dbg[1] until the new run resets its state
        # machine: only a "done" seen after a running state of this run stops it.
        self._calib_seen_running = False
        self._max_torque = 600
        self._product_code = 0
        self._generation = infineon.STM32
        self._infineon_calibration = None
        self._calibration_incomplete = False
        self._device_name = ""
        self._hw_version = ""
        self._fw_version = ""
        self._error_code_603f_cache = 0
        self._error_code_603f_cache_mono = 0.0
        self._hours_vs_s = 0
        self._hours_motor_s = 0
        self._hours_cache_mono = 0.0
        self._dout1 = 0
        self._ain1_mV = 0
        self._ain2_mV = 0
        self._wtemp_model_C = float("nan")
        self._wtemp_meas_C = float("nan")
        self._has_hours = False
        self._has_dout = False
        self._has_ain = False
        self._has_wtemp = False
        _extension.bridge_created(self)

    def torque_ripple_lut_json(self) -> dict:
        """Cogging LUT accumulated in the PDO thread (not the 30 Hz GUI stream)."""
        if self.motor is not None:
            return self.motor.torque_ripple_lut_snapshot()
        empty_t = [None] * TORQUE_RIPPLE_LUT_N
        return {
            "n": TORQUE_RIPPLE_LUT_N,
            "filled": 0,
            "has_data": False,
            "lut": empty_t,
            "lut_mA": empty_t,
        }

    def _hdrive_indices(self, requested: int) -> list:
        """Slave indices of daisy-chained HDrive axes, requested one included.

        Falls back to the requested index when the bus scan fails.
        """
        try:
            found = EtherCATBus.discover(
                adapter=self._adapter or None,
                pdo_config_path=self._pdo_config_path,
            )
        except Exception as exc:
            print(f"[MotorBridge] axis scan failed, using slave {requested}: {exc}")
            return [requested]
        sync_pdo_topology(self._pdo_config_path, found)
        indices = []
        for slave in found or []:
            name = str(slave.get("device_name") or slave.get("name") or "")
            if "hdrive" in name.lower():
                indices.append(int(slave["index"]))
        if not indices:
            return [requested]
        if requested not in indices:
            raise CommunicationError(
                "Please scan the bus and click on an HDrive."
            )
        return indices

    @property
    def is_infineon(self) -> bool:
        return self._connected and self._generation == infineon.INFINEON

    def start_infineon_calibration(self) -> dict:
        """Mode -99 on an Infineon drive, watched here because it ends with a restart of the drive."""
        current = self._infineon_calibration
        if current is not None and current.running:
            raise CommunicationError("Calibration is already running")
        bus, motor = self._bus, self.motor

        def link_ok():
            master = bus.master
            return bus.connected and master is not None and bus._actual_wkc >= master.expected_wkc

        self._calibration_incomplete = False
        self._infineon_calibration = infineon.Calibration(motor, link_ok).start()
        return self._infineon_calibration.status()

    def infineon_calibration_status(self) -> dict:
        cal = self._infineon_calibration
        if cal is None:
            return {"ok": True, "state": "idle", "seconds": 0.0, "note": ""}
        if cal.incomplete:
            cal.incomplete = False
            self._calibration_incomplete = True
        return cal.status()

    def check_infineon_store(self) -> None:
        """Refuse to store while the RAM of the drive holds a half-finished calibration."""
        self.infineon_calibration_status()
        cal = self._infineon_calibration
        if cal is not None and cal.running:
            raise CommunicationError("Calibration is running")
        if self._calibration_incomplete:
            raise CommunicationError("The calibration was stopped half-way. Switch the drive off and on before saving.")

    def _hold_axis(self, motor) -> None:
        motor.set_debug_outputs(list(WEBUI_DEBUG_OUTPUTS_TUNING))
        motor.set_mode(Mode.STOP)
        motor.set_controlword(0x0006)
        try:
            motor.stop()
        except Exception:
            pass
        motor.set_controlword(0x0006)

    def connect(self, adapter=None, slave_index=None, cycle_time_ms=None):
        with self._conn_lock:
            self._connect(adapter, slave_index, cycle_time_ms)

    def _connect(self, adapter, slave_index, cycle_time_ms):
        if self._connected:
            self.disconnect()
        self.lab_knobs = {}
        if adapter is not None:
            self._adapter = adapter
        if slave_index is not None:
            self._slave_index = slave_index
        if cycle_time_ms is not None:
            self._cycle_time_ms = cycle_time_ms
        requested = int(self._slave_index)
        indices = self._hdrive_indices(requested)
        lead = HDriveETC(
            auto_enable=False,
            adapter=self._adapter,
            slave_index=indices[0],
            cycle_time_ms=self._cycle_time_ms,
            pdo_config_path=self._pdo_config_path,
            realtime=False,
        )
        bus = lead.create_bus()
        bus.auto_reconnect = True
        motors = {}

        def _connection_lost():
            # The bus sends the last targets while it brings the drives up again: they must be STOP.
            for motor in motors.values():
                motor.stop()
            self._calibration_incomplete = False  # the drive restarted with its stored values

        bus.on_connection_lost = _connection_lost
        try:
            for idx in indices:
                if idx == indices[0]:
                    motor = lead
                    motor._bus = bus
                    motor._owns_bus = False
                    bus.register_slave(motor)
                else:
                    motor = HDriveETC(
                        auto_enable=False,
                        slave_index=idx,
                        bus=bus,
                        cycle_time_ms=lead.cycle_time * 1000.0,
                        pdo_config_path=self._pdo_config_path,
                        realtime=False,
                    )
                motor.rx_timeout_us = lead.rx_timeout_us
                motors[idx] = motor
            bus.open()
        except Exception:
            try:
                bus.close()
            except Exception:
                pass
            self._bus = None
            self._motors = {}
            raise
        try:
            bus.wait_settled(timeout=0.8)
        except Exception:
            pass
        for motor in motors.values():
            motor.master = bus.master
            self._hold_axis(motor)
        self._bus = bus
        self._motors = motors
        self.motor = motors[requested]
        self._slave_index = requested
        self._cycle_time_ms = lead.cycle_time * 1000.0
        self._connected = True
        # 0x6638 (torque ripple compensation) stays as the drive has it: 0x6637 = 2 stores it, a 0 written here would end up in the EEPROM.
        self._activate_current_axis()
        _extension.attach(self)
        print(f"[MotorBridge] Connected {len(motors)} axis/axes, "
              f"active slave {self._slave_index} — {self._device_name} "
              f"hw={self._hw_version} fw={self._fw_version} "
              f"max_torque={self._max_torque} "
              f"hours={int(self._has_hours)} dout={int(self._has_dout)} "
              f"ain={int(self._has_ain)} wtemp={int(self._has_wtemp)}")
        self._start_port_poll()

    def _activate_current_axis(self) -> None:
        """Reload identity and caches for the axis the UI is showing."""
        self._object_cache.clear()
        self._error_code_603f_cache = 0
        self._error_code_603f_cache_mono = 0.0
        self._hours_cache_mono = 0.0
        self._recompute_max_torque_mnm()
        self._read_device_identity()
        self._probe_optional_objects()
        self._generation = infineon.generation(self._device_name, self._sdo_present)
        self.motor.scope.raw_position = not self.is_infineon
        if self._generation == infineon.INFINEON:
            # DEBUG5..7 have another meaning there (ripple gains): keep them 0.
            self.motor.set_debug_outputs(list(WEBUI_DEBUG_OUTPUTS))
        self._refresh_axes()
        _save_net_config(self._pdo_config_path, self._adapter,
                         self._slave_index, self._cycle_time_ms)

    def _refresh_axes(self) -> None:
        previous = {a["index"]: a for a in self._axes}
        axes = []
        master = self.motor._get_master() if self.motor else None
        for idx in sorted(self._motors):
            name = ""
            if master is not None:
                try:
                    name = sdo_read_visible_string(master.slaves[idx], 0x1008) or ""
                except Exception:
                    name = ""
            exercise, detail = _extension.axis_exercise(idx)
            prev = previous.get(idx) or {}
            axes.append({
                "index": idx,
                "name": name or "HDrive",
                "label": f"Axis {idx + 1}",
                "exercise": exercise,
                "exercise_detail": detail,
                "active": idx == self._slave_index,
                "in_link": prev.get("in_link"),
                "out_link": prev.get("out_link"),
            })
        self._axes = axes

    def _start_port_poll(self) -> None:
        self._stop_port_poll()
        self._port_stop = threading.Event()
        self._port_logged = None
        self._port_thread = threading.Thread(
            target=self._port_poll, name="hdrive-port-link", daemon=True,
        )
        self._port_thread.start()

    def _stop_port_poll(self) -> None:
        self._port_stop.set()
        thread = self._port_thread
        self._port_thread = None
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.0)

    def _port_poll(self) -> None:
        while not self._port_stop.is_set():
            self._sample_port_links()
            if self._port_stop.wait(1.0):
                return

    def _sample_port_links(self) -> None:
        if not self._connected or not self._adapter or self._bus is None:
            return
        try:
            count = len(self._bus.master.slaves)
        except Exception:
            count = 0
        if count <= 0:
            return
        try:
            rows = read_port_links(self._adapter, count)
        except OSError as exc:
            print(f"[BUS] port link read failed: {exc}")
            return
        by_index = {row["index"]: row for row in rows}
        self._port_rows = by_index
        signature = tuple(
            (row["index"], row["in_link"], row["out_link"]) for row in rows
        )
        if signature != self._port_logged:
            self._port_logged = signature
            parts = []
            for row in rows:
                inn = "?" if row["in_link"] is None else int(bool(row["in_link"]))
                out = "?" if row["out_link"] is None else int(bool(row["out_link"]))
                parts.append(f"slave {row['index']} IN={inn} OUT={out}")
            print("[BUS] " + "  ".join(parts))
        for axis in self._axes:
            row = by_index.get(axis.get("index"))
            if not row:
                continue
            axis["in_link"] = row["in_link"]
            axis["out_link"] = row["out_link"]

    def select_axis(self, slave_index: int) -> None:
        """Point the web UI at another daisy-chained HDrive. Others stay in STOP."""
        if not self._connected:
            raise CommunicationError("Not connected")
        slave_index = int(slave_index)
        if slave_index not in self._motors:
            raise CommunicationError(f"Axis {slave_index + 1} is not on the bus")
        if slave_index == self._slave_index:
            return
        owned = _extension.owned_slaves()
        previous = self.motor
        if previous is not None and previous.slave_index not in owned:
            try:
                self._hold_axis(previous)
            except Exception:
                pass
        self.motor = self._motors[slave_index]
        self._slave_index = slave_index
        if slave_index not in owned:
            self._hold_axis(self.motor)
        self._activate_current_axis()
        print(f"[MotorBridge] UI axis -> slave {slave_index} "
              f"({self._device_name})")

    def public_status(self) -> dict:
        connected = self._connected
        return {
            "ok": True,
            "connected": connected,
            "adapter": self._adapter,
            "slave": self._slave_index,
            "cycle": self._cycle_time_ms,
            "device": self._device_name if connected else "",
            "hw": self._hw_version if connected else "",
            "fw": self._fw_version if connected else "",
            "max_torque_mnm": self._max_torque if connected else None,
            "product_code": self._product_code if connected else None,
            "generation": self._generation if connected else "",
            "axes": list(self._axes) if connected else [],
            **(self._caps() if connected else {
                "has_hours": False, "has_dout": False, "has_ain": False, "has_wtemp": False,
            }),
        }

    # UI torque ceilings from commissioned CoE 0x1018:02 (0 = NEMA17, 1 = NEMA23).
    # Matches firmware EEPROM motorMaxTorque (HDrive17 = 600 mNm, HDrive23 = 2000 mNm).
    _TORQUE_CAP_NEMA17_MNM = 600
    _TORQUE_CAP_NEMA23_MNM = 2000

    def hdrive_sample(self):
        """(torque mNm, speed deg/s) of the UI axis, straight from the last PDO.

        Torque is km * Iq. Web-UI debug mode: 0x1A05 slot 6 is mNm (same value
        as the dashboard). Otherwise 0x6077, per mille of 0x6072 when that is set.
        Speed is 0x606C (deg/s).
        """
        motor = self.motor
        if motor is None:
            return None, None
        status = motor.get_status()
        vel = status.get("velocity")
        return self._hdrive_torque_from(motor, status), None if vel is None else float(vel)

    def _hdrive_torque_from(self, motor, status):
        debug_out = getattr(motor, "_target_debug_outputs", None)
        d0 = int(debug_out[0]) if debug_out else WEBUI_DEBUG_MODE
        dbg = status.get("debug_values")
        if d0 == WEBUI_DEBUG_MODE and dbg is not None and len(dbg) > 6:
            return float(dbg[6])
        raw = status.get("torque")
        if raw is None:
            return None
        return raw * self._tmax_6072 / 1000.0 if self._tmax_6072 > 0 else float(raw)

    def _recompute_max_torque_mnm(self) -> None:
        """UI torque ceiling (mNm) from CoE: 0x1018:02 and 0x6072.

        NEMA17 / HDrive17 (product code 0) → 600 mNm,
        NEMA23 / HDrive23 (product code 1) → 2000 mNm.
        If Max torque 0x6072 is set, the command range is also limited to that.
        """
        if not self._connected or not self.motor:
            return
        try:
            product = self.motor.read_sdo(0x1018, 0x02, data_type="I")
            if product is None:
                product = self.motor.read_sdo(0x1018, 0x02)
            pc = int(product) if product is not None else 0
            self._product_code = pc
            type_cap = (
                self._TORQUE_CAP_NEMA23_MNM if pc == 1
                else self._TORQUE_CAP_NEMA17_MNM
            )
            tmax = self.motor.read_sdo(0x6072, 0x00, data_type="H")
            if tmax is None:
                tmax = self.motor.read_sdo(0x6072, 0x00)
            tmax_i = int(tmax) if tmax is not None else 0
            self._tmax_6072 = tmax_i
            if tmax_i > 0:
                self._max_torque = max(10, min(type_cap, tmax_i))
            else:
                self._max_torque = type_cap
        except Exception:
            self._max_torque = self._TORQUE_CAP_NEMA17_MNM

    def _read_device_identity(self):
        """Read CoE 0x1008 / 0x1009 / 0x100A. Keep the last good value on SDO miss."""
        if not self.motor:
            return
        try:
            slave = self.motor._get_master().slaves[self.motor.slave_index]
        except Exception:
            return
        for attr, idx in [("_device_name", 0x1008),
                          ("_hw_version", 0x1009),
                          ("_fw_version", 0x100A)]:
            got = sdo_read_visible_string(slave, idx)
            if got:
                setattr(self, attr, got)

    def _sdo_present(self, index, subindex) -> bool:
        """True if the slave answers one SDO read (no size retries)."""
        if not self.motor:
            return False
        try:
            master = self.motor._get_master()
            if not master:
                return False
            raw = master.slaves[self.motor.slave_index].sdo_read(index, subindex)
            return raw is not None and len(raw) > 0
        except Exception:
            return False

    def _probe_optional_objects(self):
        """XMC has GPIO digital IN only; STM32 Flex adds hours, analog IN, dout."""
        self._has_hours = self._sdo_present(0x66A0, 0x01)
        self._has_dout = self._sdo_present(0x6695, 0x00)
        self._has_ain = self._sdo_present(0x6696, 0x00)
        self._has_wtemp = self._sdo_present(0x66B4, 0x01)

    def _caps(self) -> dict:
        return {
            "has_hours": bool(self._has_hours),
            "has_dout": bool(self._has_dout),
            "has_ain": bool(self._has_ain),
            "has_wtemp": bool(self._has_wtemp),
        }

    def disconnect(self):
        with self._conn_lock:
            self._disconnect()

    def _disconnect(self):
        self._stop_port_poll()
        _extension.detach(self)
        self._port_rows = {}
        if self._connected and (self._bus or self.motor):
            self._connected = False  # requests that start now see "not connected"
            bus = self._bus
            if bus is not None:
                try:
                    bus.close()
                except Exception:
                    pass
            elif self.motor:
                try:
                    self.motor.disconnect()
                except Exception:
                    pass
            for motor in self._motors.values():
                motor.master = None
                motor._bus = None
            self._bus = None
            self._motors = {}
            self._axes = []
            self.motor = None
            self._object_cache.clear()
            self._hours_cache_mono = 0.0
            self._has_hours = False
            self._has_dout = False
            self._has_ain = False
            self._has_wtemp = False
            self._wtemp_model_C = float("nan")
            self._wtemp_meas_C = float("nan")
            self._dout1 = 0
            self._ain1_mV = 0
            self._ain2_mV = 0
            print("[MotorBridge] Disconnected")

    @property
    def connected(self):
        return self._connected

    def invalidate_error_code_603f_cache(self) -> None:
        """Next telemetry sample will re-read 0x603F (e.g. after fault reset)."""
        self._error_code_603f_cache_mono = 0.0

    def _get_error_code_603f_cached(self) -> int:
        """Read CiA 402 ErrorCode (0x603F:00) via SDO, rate-limited to avoid bus load."""
        if not self._connected or not self.motor:
            return 0
        now = time.monotonic()
        if now - self._error_code_603f_cache_mono < 0.05:
            return self._error_code_603f_cache
        self._error_code_603f_cache_mono = now
        try:
            v = self.motor.get_error_code()
            self._error_code_603f_cache = int(v) & 0xFFFF if v is not None else 0
        except Exception:
            pass
        return self._error_code_603f_cache

    def _get_operating_hours_cached(self):
        """Read optional 0x66A0 hours, 0x66B4 winding temperature and STM32 analog/dout, at most once per second."""
        if not self._connected or not self.motor:
            return self._hours_vs_s, self._hours_motor_s
        now = time.monotonic()
        if now - self._hours_cache_mono < 1.0:
            return self._hours_vs_s, self._hours_motor_s
        self._hours_cache_mono = now
        if self._has_hours:
            try:
                vs = self.motor.read_sdo(0x66A0, 0x01, data_type="I")
                mot = self.motor.read_sdo(0x66A0, 0x02, data_type="I")
                if vs is not None:
                    self._hours_vs_s = int(vs) & 0xFFFFFFFF
                if mot is not None:
                    self._hours_motor_s = int(mot) & 0xFFFFFFFF
            except Exception:
                pass
        if self._has_dout:
            try:
                dout = self.motor.read_sdo(0x6695, 0x00, data_type="B")
                if dout is not None:
                    self._dout1 = int(dout) & 1
                    self._object_cache[(0x6695, 0)] = self._dout1
            except Exception:
                pass
        if self._has_ain:
            try:
                ain1 = self.motor.read_sdo(0x6696, 0x00, data_type="H")
                ain2 = self.motor.read_sdo(0x6697, 0x00, data_type="H")
                if ain1 is not None:
                    self._ain1_mV = int(ain1) & 0xFFFF
                    self._object_cache[(0x6696, 0)] = self._ain1_mV
                if ain2 is not None:
                    self._ain2_mV = int(ain2) & 0xFFFF
                    self._object_cache[(0x6697, 0)] = self._ain2_mV
            except Exception:
                pass
        if self._has_wtemp:
            # 0x66B4:01 thermal model, :02 last valid coil-resistance measurement; INT16 0.1 degC, -32768 = none.
            def _deci_c(raw):
                return float("nan") if raw is None or int(raw) == -32768 else int(raw) / 10.0
            try:
                self._wtemp_model_C = _deci_c(self.motor.read_sdo(0x66B4, 0x01, data_type="h"))
                self._wtemp_meas_C = _deci_c(self.motor.read_sdo(0x66B4, 0x02, data_type="h"))
            except Exception:
                pass
        return self._hours_vs_s, self._hours_motor_s

    @staticmethod
    def _f32_bits_u32(x: float) -> int:
        """Reinterpret IEEE-754 binary32 bits as uint32 (PDO packed integers)."""
        return struct.unpack("<I", struct.pack("<f", float(x)))[0]

    @staticmethod
    def _looks_like_u16_float(x: float) -> bool:
        """True if *x* is a numeric UINT16 (legacy error/statusword slot)."""
        try:
            v = float(x)
        except (TypeError, ValueError):
            return False
        if not (0.0 <= v <= 65535.0):
            return False
        try:
            return v == int(v)
        except (ValueError, OverflowError):
            return False

    @staticmethod
    def _looks_like_din_float(x: float) -> bool:
        """True if *x* is a legacy DIN slot (0..3 stored as a real float)."""
        try:
            v = float(x)
        except (TypeError, ValueError):
            return False
        return v in (0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0)

    # --- Binary telemetry ---

    def get_binary_telemetry(self) -> bytes:
        """Build a 28-float (112-byte) REAL32 telemetry packet.

        When DEBUG0 is firmware mode 4 (Web UI dataset), floats 0..15 are a
        1:1 copy of TxPDO 0x1A05.  Do not scramble those indices.

        During encoder calibration the drive publishes debug mode 7
        (``[15] = -7``). Those 16 floats pass through unmapped so the GUI can
        render the calibration state machine. Finish detection uses CiA
        ``mode_display`` from 0x1A00, not debug slot [9].

        Float 16 is the backend PDO capture rate in Hz; 17 is the packed
        torque-ripple LUT word (0 if this frame is not a cogging sample).
        In web-UI mode packed uint32 slots are unpacked so GUI indices stay
        stable: [10]=Vp V, [18]=Vs V, [7]=error 0x603F, [15]=statusword 0x6041,
        [19]=encoder compact LUT stream.  Legacy debug mode 2 still uses the
        historical remap.

        [20]=PWM ISR runtime µs, [21]=period jitter µs (0 if firmware
        does not map TxPDO 0x1A06 / 0x66B0–0x66B3).
        [22]=VS operating hours, [23]=motor-enabled hours (from CoE 0x66A0).
        [24]=analog IN1 mV (0x6696), [25]=analog IN2 mV (0x6697).
        [26]=winding temperature model degC (0x66B4:01), [27]=last measured winding temperature degC (0x66B4:02); NaN if absent.
        DIN slot [14] bits: 0=IN1, 1=IN2, 2=OUT1 (0x6695), 3=DRV nFAULT asserted.
        """
        if not self._connected or not self.motor:
            return b"\x00" * 112
        status = self.motor.get_status()
        dbg = _telemetry_dbg16(status)
        if not _test_lock.locked():
            self._get_operating_hours_cached()
        try:
            capture_hz = float(self.motor.get_capture_hz())
        except Exception:
            capture_hz = 0.0

        debug_out = getattr(self.motor, "_target_debug_outputs", None)
        d0 = int(debug_out[0]) if debug_out else WEBUI_DEBUG_MODE
        calib_dbg = is_calib_debug_pdo(dbg)
        webui = (d0 in (WEBUI_DEBUG_MODE, CALIB_DEBUG_MODE)) and not calib_dbg

        if calib_dbg:
            values = list(dbg[:16]) + [capture_hz, 0.0, 0.0, 0.0]
            if abs(float(values[15]) + 7.0) >= 0.5:
                values[15] = CALIB_DEBUG_SENTINEL
            decoded = decode_torque_ripple_lut_word(values[14])
            if decoded is not None:
                values[17] = encode_torque_ripple_lut_http(*decoded)
        elif webui:
            # Error code is already in PDO float [7]; skip the 0x603F SDO.
            # [17] is packed cogging LUT or 0 — never _UI_HZ (30 → LUT[0] = −816 mA).
            values = list(dbg[:16]) + [capture_hz, 0.0, 0.0, 0.0]
            if self.is_infineon:
                values[1] = float(status.get("position", values[1]))  # its debug position is without the zero offset
            v10 = values[10]
            # New FW: [10] is uint32 bit-cast (Vs_mV | Vp_mV<<16), not a 0–80 V float.
            legacy_vp_float = 1.0 <= v10 <= 80.0
            if not legacy_vp_float:
                u = self._f32_bits_u32(v10)
                values[18] = float(u & 0xFFFF) * 0.001
                values[10] = float((u >> 16) & 0xFFFF) * 0.001
                # New FW: [7]=error|statusword<<16, [15]=LUT stream.
                # Intermediate FW still puts numeric UINT16s in [7]/[15].
                v7, v15 = values[7], values[15]
                if not (self._looks_like_u16_float(v7) and self._looks_like_u16_float(v15)):
                    u7 = self._f32_bits_u32(v7)
                    values[19] = v15
                    values[7] = float(u7 & 0xFFFF)
                    values[15] = float((u7 >> 16) & 0xFFFF)
            packed14 = values[14]
            decoded = decode_torque_ripple_lut_word(packed14)
            if decoded is not None:
                values[17] = encode_torque_ripple_lut_http(*decoded)
            # XMC web-UI dataset writes IN1/IN2 as a plain 0..3 float in [14].
            # Keep that when the float is a small integer; 0x1A00 is the fallback.
            raw_din = None
            try:
                raw14 = float(packed14)
                if raw14 == int(raw14) and 0.0 <= raw14 <= 7.0:
                    raw_din = int(raw14) & 0x3
            except (TypeError, ValueError):
                raw_din = None
            din = raw_din
            nfault = 0
            packed_lut = values[19] if values[19] else None
            if packed_lut is not None:
                try:
                    u15 = self._f32_bits_u32(packed_lut)
                    if (u15 >> 19) & 1:
                        din = (u15 >> 17) & 3
                        nfault = (u15 >> 20) & 1
                except (TypeError, ValueError, OverflowError, struct.error):
                    din = None
            if din is None:
                din1 = int(status.get("din1") or 0) & 1
                din2 = int(status.get("din2") or 0) & 1
                din = din1 | (din2 << 1)
            din = (int(din) & 0x3)  # IN1, IN2
            if self._has_dout:
                din |= (self._dout1 & 1) << 2
            # Bit3 = DRV8962 nFAULT (from mode-4 LUT header bit20, or error 27 fallback).
            if nfault:
                din |= 1 << 3
            elif int(values[7]) == 27:
                din |= 1 << 3
            values[14] = float(din)
        else:
            err603f = float(self._get_error_code_603f_cached())
            statusword = float(status.get("status", 0))
            din1 = int(status.get("din1") or 0) & 1
            din2 = int(status.get("din2") or 0) & 1
            din = din1 | (din2 << 1)
            if self._has_dout:
                din |= (self._dout1 & 1) << 2
            values = [
                dbg[0], dbg[1], dbg[2], dbg[3], dbg[4],
                dbg[6],
                dbg[10] * 0.1,
                err603f,
                dbg[14], dbg[11], dbg[12],
                dbg[8], dbg[7], dbg[15],
                float(din),
                statusword,
                capture_hz,
                _UI_HZ,
                0.0, 0.0,
            ]
            # Named fields from PDO 0x1A05 (mode 2: U at [12], T at [14]).
            if status.get("temperature_c") is not None:
                values[8] = float(status["temperature_c"])
            if status.get("voltage_v") is not None:
                values[10] = float(status["voltage_v"])
            if status.get("thermal_derating") is not None:
                values[5] = float(status["thermal_derating"])

        mode_i8 = int(status.get("mode_display", 0) or 0)
        if mode_i8 > 127:
            mode_i8 -= 256
        if self._calibrating:
            if is_calibration_cia_mode(mode_i8):
                self._calib_seen_active = True
                # Finished calib modes leave CiA 0x6060 at −99/−98/−97 until
                # the host writes STOP. Debug mode 7 puts the SM state in dbg[1]:
                # −97 done at ≥5; −99/−98 SAVE/STOP at ≥9.
                if calib_dbg and len(dbg) > 1:
                    try:
                        st = int(round(float(dbg[1])))
                        done = (mode_i8 == -97 and st >= 5) or (mode_i8 in (-99, -98) and st >= 9)
                        if not done:
                            self._calib_seen_running = True
                        elif self._calib_seen_running:
                            self.motor.stop()
                            self.motor.set_controlword(0x0006)
                    except (TypeError, ValueError):
                        pass
            elif self._calib_seen_active:
                self._calibrating = False
                self._calib_seen_active = False
                self._calib_seen_running = False
                self.motor.stop()
                self.motor.set_controlword(0x0006)
                try:
                    dbg_out = list(self.motor.get_debug_outputs())
                    if dbg_out and int(dbg_out[0]) == CALIB_DEBUG_MODE:
                        dbg_out[0] = WEBUI_DEBUG_MODE
                        self.motor.set_debug_outputs(dbg_out)
                except Exception:
                    pass
                print("[MotorBridge] Calibration finished — motor set to stop")

        isr_us = float(status.get("isr_runtime_us") or 0.0)
        jit_us = float(status.get("isr_jitter_us") or 0.0)
        if not _test_lock.locked():
            vs_s, mot_s = self._get_operating_hours_cached()
        else:
            vs_s, mot_s = self._hours_vs_s, self._hours_motor_s
        hours_vs = float(vs_s) / 3600.0 if self._has_hours else float("nan")
        hours_mot = float(mot_s) / 3600.0 if self._has_hours else float("nan")
        ain1 = float(self._ain1_mV) if self._has_ain else float("nan")
        ain2 = float(self._ain2_mV) if self._has_ain else float("nan")
        wt_model = self._wtemp_model_C if self._has_wtemp else float("nan")
        wt_meas = self._wtemp_meas_C if self._has_wtemp else float("nan")
        values.extend([isr_us, jit_us, hours_vs, hours_mot, ain1, ain2, wt_model, wt_meas])
        if len(values) < 28:
            values.extend([0.0] * (28 - len(values)))
        return struct.pack("<28f", *values[:28])

    # --- Object read/write ---

    def read_object(self, sdo_index, sdo_subindex):
        if sdo_index == 0x99:
            return 0
        try:
            fmt = "B" if (sdo_index, sdo_subindex) in self._SDO_U8 else (
                "H" if (sdo_index, sdo_subindex) in self._SDO_U16 else (
                "i" if (sdo_index, sdo_subindex) in self._SDO_I32 else None))
            val = self.motor.read_sdo(sdo_index, sdo_subindex, data_type=fmt)
            return val if val is not None else 0
        except Exception:
            return 0

    def write_object(self, sdo_index, sdo_subindex, value):
        if sdo_index == 0x99:
            self._handle_mode_switch(sdo_subindex, value)
            return

        pdo_demands = {
            (0x6071, 0x00): self.motor.set_torque,
            (0x6081, 0x00): self.motor.set_velocity,
        }
        key = (sdo_index, sdo_subindex)
        if key == (0x607A, 0x00):
            # GUI sends degrees; firmware 0x607A is 0.1°.
            # Optional relative=True → CiA CW bit 6 (delta from actual).
            relative = False
            if isinstance(value, dict):
                relative = bool(value.get("relative", False))
                value = value.get("value", value.get("c", 0))
            self.motor.set_position(float(value), relative=relative)
            return
        if key in pdo_demands:
            pdo_demands[key](int(value))
            return

        if key == (0x6695, 0x00) and not self._has_dout:
            return
        if self.is_infineon:
            infineon.check_write(sdo_index, value, sdo_subindex)
            if sdo_index == 0x6637 and int(value) == 2:
                self.check_infineon_store()
        # 0x6695: 1 = field out on (GPIO high / 24 V), 0 = off. Firmware copies 1:1 to PB1.
        written = int(value)
        if key in self._SDO_U8:
            self.motor.write_sdo(sdo_index, sdo_subindex, written, data_type="B")
        elif key in self._SDO_U16:
            self.motor.write_sdo(sdo_index, sdo_subindex, written, data_type="H")
        else:
            self.motor.write_sdo(sdo_index, sdo_subindex, written)
        if key == (0x6695, 0x00):
            self._dout1 = int(value) & 1
            self._object_cache[key] = self._dout1
        if sdo_index == 0x6072:
            self.motor.trigger_parameter_calculation()
            self._recompute_max_torque_mnm()
        elif sdo_index in (0x6073, 0x6630, 0x6629):
            self.motor.trigger_parameter_calculation()

    def _slave(self):
        if not self.connected or not self.motor:
            raise CommunicationError("Not connected")
        master = self.motor._get_master()
        if not master:
            raise CommunicationError("Not connected")
        return master.slaves[self.motor.slave_index]

    def read_coe_entry(self, index, sub):
        """Typed CoE SDO read (raw units, no GUI scaling)."""
        entry = coe_lookup(index, sub, load_catalog(self.is_infineon)) or {
            "index": index, "sub": sub, "kind": "raw", "fmt": None, "size": 0,
        }
        slave = self._slave()
        kind = entry.get("kind")
        if kind == "string":
            val = sdo_read_visible_string(slave, index, sub)
            if not val:
                size = int(entry.get("size") or 0)
                try:
                    raw = slave.sdo_read(index, sub, size) if size else slave.sdo_read(index, sub)
                except Exception:
                    raw = None
                val = decode_coe_visible_string(raw) if raw else ""
        else:
            size = int(entry.get("size") or 0)
            raw = None
            last_exc = None
            sizes = []
            if size:
                sizes.append(size)
            sizes.extend((0, 4, 2, 1))
            seen = set()
            for sz in sizes:
                if sz in seen:
                    continue
                seen.add(sz)
                try:
                    raw = slave.sdo_read(index, sub) if sz == 0 else slave.sdo_read(index, sub, sz)
                    if raw is not None:
                        break
                except Exception as exc:
                    last_exc = exc
                    raw = None
            if not raw:
                raise CommunicationError(
                    str(last_exc) if last_exc else f"SDO read 0x{index:04X}:{sub:02X} failed"
                )
            val = unpack_sdo(raw, entry)
        disp = format_value(val, entry)
        return {
            "ok": True,
            "index": index,
            "sub": sub,
            "value": val,
            "text": disp["text"],
            "hex": disp["hex"],
            "type": entry.get("type"),
            "access": entry.get("access"),
        }

    def write_coe_entry(self, index, sub, raw_value):
        """Typed CoE SDO write (raw units). Does not convert 0x607A degrees."""
        entry = coe_lookup(index, sub, load_catalog(self.is_infineon)) or {
            "index": index, "sub": sub, "kind": "int", "fmt": "i", "size": 4,
            "writable": True,
        }
        if entry.get("writable") is False:
            raise CommunicationError(f"0x{index:04X}:{sub:02X} is read-only")
        slave = self._slave()
        value = parse_write_value(raw_value, entry)
        if self.is_infineon:
            infineon.check_write(index, value, sub)
            if index == 0x6637 and value == 2:
                self.check_infineon_store()
        slave.sdo_write(index, sub, pack_sdo(value, entry))
        if index == 0x6695 and sub == 0:
            self._dout1 = int(value) & 1
            self._object_cache[(0x6695, 0)] = self._dout1
        try:
            return self.read_coe_entry(index, sub)
        except Exception:
            disp = format_value(value, entry)
            return {
                "ok": True,
                "index": index,
                "sub": sub,
                "value": value,
                "text": disp["text"],
                "hex": disp["hex"],
                "type": entry.get("type"),
                "access": entry.get("access"),
            }

    # --- Homing (firmware mode 6: hard stop −1…−4, limit switch IN 1 15…18, 37; hdrive_stm32 Common/Homing.h) ----
    # Raw CoE units: speeds deg/s, acceleration deg/s², distances / positions 0.1°, torque mNm.
    _HOMING_PARAMS = {
        "method": (0x6098, 0, "b"),
        "search_speed": (0x6099, 1, "I"),
        "backoff_speed": (0x6099, 2, "I"),
        "acceleration": (0x609A, 0, "I"),
        "home_offset": (0x607C, 0, "i"),
        "torque_threshold": (0x66D0, 1, "I"),
        "detect_ms": (0x66D0, 2, "I"),
        "backoff": (0x66D0, 3, "I"),
        "max_travel": (0x66D0, 4, "I"),
    }
    _HOMING_RESULTS = {
        "neg_end": (0x66D0, 5, "i"),
        "pos_end": (0x66D0, 6, "i"),
        "stroke": (0x66D0, 7, "I"),
        "free_torque": (0x66D0, 8, "I"),
        "state": (0x66D0, 9, "B"),
        "limit_min": (0x607D, 1, "i"),
        "limit_max": (0x607D, 2, "i"),
        "zero_offset": (0x6636, 0, "i"),
        "max_torque": (0x6072, 0, "H"),
    }
    HOMING_STATES = {
        0: "idle", 1: "searching first stop", 2: "backing off", 3: "searching second stop",
        4: "backing off", 5: "done", 6: "interrupted", 10: "error: no stop within max travel",
        11: "error: stroke not longer than 2x back-off", 12: "error: method not supported",
        13: "error: offset out of range",
        7: "searching limit switch", 8: "leaving limit switch", 9: "moving to encoder 0\u00b0",
        14: "error: limit switch timeout (300 s)",
        15: "error: switch edge within 1\u00b0 of encoder 0\u00b0",
    }

    def _sdo_typed_read(self, index, sub, fmt):
        size = struct.calcsize(fmt)
        raw = bytes(self._slave().sdo_read(index, sub, size))
        return struct.unpack("<" + fmt, raw[:size])[0]

    def homing_status(self):
        out = {"ok": True, "params": {}, "result": {}}
        for group, table in (("params", self._HOMING_PARAMS), ("result", self._HOMING_RESULTS)):
            for key, (index, sub, fmt) in table.items():
                try:
                    out[group][key] = self._sdo_typed_read(index, sub, fmt)
                except Exception as exc:
                    out[group][key] = None
                    out.setdefault("errors", {})[key] = str(exc)
        st = self.motor.get_status()
        sw = int(st.get("status", 0) or 0)
        out["status_word"] = sw
        out["mode_display"] = int(st.get("mode_display", 0) or 0)
        out["position_deg"] = float(st.get("position", 0) or 0)
        out["state_name"] = st.get("state_name")
        out["running"] = self.motor._homing_request is not None and out["mode_display"] == 6
        state = out["result"].get("state")
        out["result"]["state_text"] = self.HOMING_STATES.get(state, str(state))
        return out

    def homing_apply(self, params):
        for key, value in (params or {}).items():
            if key not in self._HOMING_PARAMS or value is None or value == "":
                continue
            index, sub, fmt = self._HOMING_PARAMS[key]
            self._slave().sdo_write(index, sub, struct.pack("<" + fmt, int(value)))

    def _handle_mode_switch(self, sub_key, value):
        value = int(value)
        if self.is_infineon and value not in infineon.MODE_SWITCHES:
            raise CommunicationError("This mode is not available on the HDrive-ETC")
        if value == 0:
            self.motor.stop()
            self.motor.set_controlword(0x0006)
        elif value == 128:
            self.motor.set_mode(Mode.TORQUE)
            self.motor.clear_controlword()
        elif value == 130:
            self.motor.set_mode(Mode.VELOCITY)
            self.motor.clear_controlword()
        elif value == 140:
            # Firmware −5: drive to torque (0x6071 torque + direction, |0x60FF| speed limit)
            self.motor.set_mode(Mode.TORQUE_SPEEDLIMIT)
            self.motor.clear_controlword()
        elif value == 135:
            # AXIS_STATE_MOTORMODE_SPEED = 3 — profile velocity path planner
            if not getattr(self.motor, "_target_velocity", 0):
                self.motor.set_velocity(2000)
            self.motor.set_mode(Mode.PROFILE_VELOCITY)
            self.motor.clear_controlword()
            print("[MotorBridge] 0x6060 = 3 (AXIS_STATE_MOTORMODE_SPEED)")
        elif value == 133:
            # CSP — cyclic synchronous position, no path planner (firmware mode 8)
            self.motor.set_mode(Mode.POSITION)
            self.motor.clear_controlword()
        elif value == 129:
            # AXIS_STATE_MOTORMODE_POSITION = 1 — firmware path planner
            if not getattr(self.motor, "_target_velocity", 0):
                self.motor.set_velocity(2000)
            self.motor.set_mode(Mode.PROFILE_POSITION)
            self.motor.clear_controlword()
            print("[MotorBridge] 0x6060 = 1 (AXIS_STATE_MOTORMODE_POSITION)")
        elif value == 134:
            # Firmware AXIS_STATE_STEPPER = −3. Open-loop voltage mode needs
            # Iq (0x6071) and velocity (0x60FF). Do not SDO-touch 0x6072 here —
            # that recalculation path stalls the power stage.
            if int(getattr(self.motor, "_target_torque", 0) or 0) < 20:
                self.motor.set_torque(100)
            if not getattr(self.motor, "_target_velocity", 0):
                self.motor.set_velocity(2000)
            self.motor.set_mode(Mode.STEPPER)
            self.motor.clear_controlword()
            print("[MotorBridge] 0x6060 = -3 (AXIS_STATE_STEPPER) "
                  f"Iq={self.motor._target_torque} "
                  f"vel={self.motor._target_velocity}")
        elif value in (
            Mode.HOMING_NEG_ADVANCED,
            Mode.HOMING_POS_ADVANCED,
            Mode.HOMING_NEG_SIMPLE,
            Mode.HOMING_POS_SIMPLE,
        ):
            if not getattr(self.motor, "_target_velocity", 0):
                self.motor.set_velocity(360)
            self.motor.set_mode(int(value))
            self.motor.clear_controlword()
            print(f"[MotorBridge] 0x6060 = {int(value)} (limit-switch homing)")
        elif value == 8:
            self.motor.set_mode(Mode.POSITION)
            self.motor.clear_controlword()
        else:
            self.motor.set_mode(Mode.STOP)
            self.motor.set_controlword(0x0006)

    # 0x6620 damping factors are UINT8 (0…140).
    _SDO_U8 = {
        (0x60FE, 0x00), (0x6620, 0x01), (0x6620, 0x02), (0x6620, 0x03),
        (0x6638, 0x00), (0x6646, 0x00), (0x6695, 0x00),
    }
    _SDO_U16 = {
        (0x6696, 0x00), (0x6697, 0x00), (0x66F2, 0x00),
    }
    # Signed INT32 manufacturer / motion objects (XMC4800 ObjectDictionary).
    _SDO_I32 = {
        (0x6062, 0x00), (0x6064, 0x00), (0x606B, 0x00), (0x606C, 0x00),
        (0x607A, 0x00), (0x607F, 0x00),
        (0x6629, 0x00),
        (0x6630, 0x00), (0x6631, 0x00), (0x6632, 0x00),
        (0x6633, 0x00), (0x6634, 0x00), (0x6635, 0x00), (0x6636, 0x00),
        (0x6640, 0x01), (0x6640, 0x02), (0x6640, 0x03),
        (0x6645, 0x01), (0x6645, 0x02), (0x6645, 0x03),
        (0x6645, 0x04), (0x6645, 0x05),
        (0x6660, 0x01), (0x6660, 0x02), (0x6660, 0x03),
        (0x6660, 0x04), (0x6660, 0x05), (0x6660, 0x06),
    }

    def read_all_objects(self) -> str:
        """Read known SDO objects and return as ``"idx,sub,val;..."``.

        Failed reads keep the last good cached value instead of writing 0
        (which made motor fields flicker empty / zero).
        """
        entries = []

        def _sdo(idx, sub):
            key = (idx, sub)
            if key in self._SDO_U8:
                fmt = "B"
            elif key in self._SDO_U16:
                fmt = "H"
            elif key in self._SDO_I32:
                fmt = "i"
            else:
                fmt = None
            try:
                v = self.motor.read_sdo(idx, sub, data_type=fmt)
                if v is not None and key in self._SDO_U8:
                    v = int(v) & 0xFF
                if v is not None and key in self._SDO_U16:
                    v = int(v) & 0xFFFF
                if v is not None:
                    self._object_cache[key] = v
                    return v
            except Exception:
                pass
            return self._object_cache.get(key)

        self._read_device_identity()

        def _id_entry(idx, raw):
            if not raw:
                return
            # objL is idx,sub,val; — strip separators so the GUI parser stays intact.
            safe = str(raw).replace(";", " ").replace(",", " ").strip()
            if safe:
                entries.append(f"{idx},{0x00},{safe}")

        _id_entry(0x1008, self._device_name)
        _id_entry(0x1009, self._hw_version)
        _id_entry(0x100A, self._fw_version)

        for idx, sub in [
            (0x1018, 0x01), (0x1018, 0x02), (0x1018, 0x03), (0x1018, 0x04),
            (0x6041, 0x00), (0x6061, 0x00), (0x6064, 0x00), (0x606C, 0x00),
            (0x6077, 0x00), (0x603F, 0x00), (0x6079, 0x00),
            (0x6062, 0x00), (0x606B, 0x00), (0x6071, 0x00),
            (0x607A, 0x00), (0x607F, 0x00), (0x6072, 0x00), (0x6073, 0x00),
            (0x6083, 0x00), (0x6084, 0x00), (0x60A4, 0x00), (0x608F, 0x01), (0x608F, 0x02),
            (0x60FE, 0x00),
            (0x6691, 0x00), (0x6692, 0x00),
            (0x6629, 0x00),
            (0x6630, 0x00), (0x6631, 0x00), (0x6632, 0x00),
            (0x6633, 0x00), (0x6634, 0x00), (0x6635, 0x00), (0x6636, 0x00),
            (0x6638, 0x00),
            (0x6640, 0x01), (0x6640, 0x02), (0x6640, 0x03),
            (0x6620, 0x01), (0x6620, 0x02), (0x6620, 0x03),
            (0x6645, 0x01), (0x6645, 0x04), (0x6645, 0x05),
            (0x6660, 0x01), (0x6660, 0x02), (0x6660, 0x03),
            (0x6660, 0x04), (0x6660, 0x05), (0x6660, 0x06),
        ]:
            v = _sdo(idx, sub)
            if v is not None:
                entries.append(f"{idx},{sub},{v}")

        extra = []
        if self._has_dout:
            extra.append((0x6695, 0x00))
        if self._has_ain:
            extra.extend(((0x6696, 0x00), (0x6697, 0x00)))
        for idx, sub in extra:
            v = _sdo(idx, sub)
            if v is not None:
                entries.append(f"{idx},{sub},{v}")

        return ";".join(entries)

    _CONFIG_OBJECTS = [
        (0x6072, 0x00), (0x6073, 0x00), (0x607F, 0x00),
        (0x6083, 0x00), (0x6084, 0x00), (0x60A4, 0x00), (0x6629, 0x00),
        (0x6630, 0x00), (0x6631, 0x00), (0x6632, 0x00),
        (0x6633, 0x00), (0x6634, 0x00), (0x6635, 0x00), (0x6636, 0x00),
        (0x6638, 0x00), (0x60FE, 0x00),
        (0x6620, 0x01), (0x6620, 0x02), (0x6620, 0x03),
        (0x6640, 0x01), (0x6640, 0x02), (0x6640, 0x03),
        (0x6645, 0x01), (0x6645, 0x02), (0x6645, 0x03),
        (0x6645, 0x04), (0x6645, 0x05),
        (0x6660, 0x01), (0x6660, 0x02), (0x6660, 0x03),
        (0x6660, 0x04), (0x6660, 0x05), (0x6660, 0x06),
        (0x6646, 0x00),  # last: older firmware does not have it, a file with it stops here on import
    ]

    def export_config(self) -> dict:
        objects = []
        for idx, sub in self._CONFIG_OBJECTS:
            if (idx, sub) in self._SDO_U8:
                fmt = "B"
            elif (idx, sub) in self._SDO_U16:
                fmt = "H"
            elif (idx, sub) in self._SDO_I32:
                fmt = "i"
            else:
                fmt = None
            try:
                v = self.motor.read_sdo(idx, sub, data_type=fmt)
            except Exception:
                v = None
            if v is not None:
                objects.append({"index": idx, "sub": sub, "value": int(v)})
        return {
            "format": "hdrive-etc-config",
            "version": 1,
            "device": self._device_name,
            "fw": self._fw_version,
            "hw": self._hw_version,
            "objects": objects,
        }

    def import_config(self, payload: dict) -> int:
        objs = payload.get("objects") or []
        device = str(payload.get("device") or "")
        if "ETC" in device and ("ETC2" not in device) != self.is_infineon:
            raise CommunicationError(f"The file is from another drive type ({device})")
        read_only = {(e["index"], e["sub"]) for e in load_catalog(self.is_infineon) if not e["writable"]}
        n = 0
        for item in objs:
            idx = int(item["index"])
            sub = int(item.get("sub", 0))
            if (idx, sub) in read_only or idx == 0x99:  # 0x99 is a mode button of the GUI, not an object
                continue
            self.write_object(idx, sub, int(item["value"]))
            n += 1
        return n

    def firmware_update(self, data: bytes, filename: str = "firmware.efw") -> dict:
        image = infineon.image_generation(data)
        if self._connected and image and image != self._generation:
            raise CommunicationError("This firmware file belongs to the other drive type: "
                                     f"it is for the {'HDrive-ETC' if image == infineon.INFINEON else 'HDrive-ETC2'}")
        adapter = self._adapter
        slave = self._slave_index
        if self._connected:
            self.disconnect()
        HDriveETC.update_firmware_foe(
            adapter=adapter,
            data=data,
            filename=filename,
            slave_index=slave,
        )
        return {
            "ok": True,
            "bytes": len(data),
            "note": "Drive is restarting.",
        }


_PRODUCT_STATE_NAMES = {
    0: "open",
    1: "provisioning",
    2: "closed",
    3: "locked",
}


def _product_state_name(code) -> str | None:
    if code is None:
        return None
    try:
        code = int(code)
    except (TypeError, ValueError):
        return None
    return _PRODUCT_STATE_NAMES.get(code, "unknown")


def param_integrity_status() -> dict:
    """Read CoE 0x66F1 (live/NVM CRC + match) for CRA config fingerprinting."""
    out = {
        "ok": False,
        "live_crc": None,
        "nvm_crc": None,
        "match": None,
        "live_crc_hex": None,
        "nvm_crc_hex": None,
    }
    if not motor_bridge or not motor_bridge.connected or not motor_bridge.motor:
        out["error"] = "Not connected"
        return out
    try:
        live = int(motor_bridge.motor.read_sdo(0x66F1, 0x01, data_type="H")) & 0xFFFF
        nvm = int(motor_bridge.motor.read_sdo(0x66F1, 0x02, data_type="H")) & 0xFFFF
        match = int(motor_bridge.motor.read_sdo(0x66F1, 0x03, data_type="B")) & 0xFF
        out.update(
            {
                "ok": True,
                "live_crc": live,
                "nvm_crc": nvm,
                "match": bool(match),
                "live_crc_hex": f"0x{live:04X}",
                "nvm_crc_hex": f"0x{nvm:04X}",
                "note": (
                    "Live equals NVM — no unsaved user-parameter changes."
                    if match
                    else "Live differs from NVM — save with 0x6637=2 to persist."
                ),
            }
        )
    except Exception as exc:
        out["error"] = f"Cannot read parameter integrity (0x66F1): {exc}"
    return out


# ---------------------------------------------------------------------------
# Test script runners
# ---------------------------------------------------------------------------

_test_lock = threading.Lock()
_test_abort = threading.Event()


def _inc14_to_deg(inc: float) -> float:
    return float(inc) * 360.0 / _CALIB_INC14_PER_REV


# Cogging-compensation settings (firmware CoggingLut::settings, hdrive_stm32 Control/CoggingLut.h).
# 0x6637 = 63 set one (DEBUG1 = id | int24 value << 8), 64 store in EEPROM, 65 defaults (RAM).
# Readback: debug layout 11, tx[0..3] = values in wire units, [5] record in EEPROM, [6] unsaved, [15] = 111.
# Keep ids, ranges and defaults in step with CoggingLut::kParamRange.
RIPPLE_SETTINGS_PARAMS = [
    {"key": "harmonics", "id": 0, "min": 1, "max": 16, "default": 16},
    {"key": "sign_bias_dbins", "id": 1, "min": -500, "max": 500, "default": 0},
    {"key": "sign_blend_ma", "id": 2, "min": 0, "max": 1000, "default": 0},
    {"key": "lead_us", "id": 3, "min": 0, "max": 2000, "default": 0},
]
_RIPPLE_SETTINGS_BY_KEY = {p["key"]: p for p in RIPPLE_SETTINGS_PARAMS}


def _ripple_settings_read(motor):
    """Debug layout 11. None if unavailable (older firmware, or a calibration forces layout 7)."""
    prev = motor.get_debug_outputs()
    try:
        motor.patch_debug_outputs({0: 11})
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.35:
            dbg = (motor.get_status() or {}).get("debug_values") or []
            if len(dbg) >= 16 and abs(float(dbg[15]) - 111.0) < 0.5:
                out = {p["key"]: int(round(float(dbg[p["id"]]))) for p in RIPPLE_SETTINGS_PARAMS}
                out["stored"] = int(round(float(dbg[5]))) != 0
                out["unsaved"] = int(round(float(dbg[6]))) != 0
                return out
            time.sleep(0.02)
        return None
    finally:
        motor.patch_debug_outputs({0: int(prev[0]) if prev else 4})


RIPPLE_REPORT_LAYOUT = 29
ENCODER_REPORT_LAYOUT = 30


def _calib_report(motor, layout: int) -> tuple[list[float] | None, dict]:
    """Frame of a calibration report (debug layout, tx[15] = 10 * layout + 1), or None and the answer for the GUI."""
    prev = motor.get_debug_outputs()
    calibrating = False
    try:
        motor.patch_debug_outputs({0: layout})
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.6:
            dbg = (motor.get_status() or {}).get("debug_values") or []
            if len(dbg) >= 16:
                mark = float(dbg[15])
                if abs(mark - (layout * 10 + 1)) < 0.5:
                    return [float(v) for v in dbg[:15]], {}
                calibrating = abs(mark + CALIB_DEBUG_MODE) < 0.5
            time.sleep(0.02)
    finally:
        motor.patch_debug_outputs({0: int(prev[0]) if prev else WEBUI_DEBUG_MODE})
    if calibrating:
        return None, {"ok": False, "error": "A calibration is running"}
    return None, {"ok": False, "unsupported": True, "error": "Firmware without a calibration report"}


def _ripple_report(motor) -> dict:
    """Result of the last −97 since the drive was started.

    result: 0 none, 1 passed, 2 running, 3 aborted, 4 blocked, 5 inertia unclear, 6 not better.
    Older firmware does not have the layout: "unsupported".
    """
    d, answer = _calib_report(motor, RIPPLE_REPORT_LAYOUT)
    if d is None:
        return answer
    return {"ok": True, "result": int(round(d[0])), "before_mA": d[1], "after_mA": d[2],
            "table_mA": d[3], "inertia_gcm2": d[4], "time_s": d[5], "max_error_deg": d[6],
            "waves": int(round(d[7]))}


def _encoder_report(motor) -> dict:
    """Result of the last −99 since the drive was started.

    result: 0 none, 1 refined with the motor running, 2 running, 3 aborted (old table kept), 4 did not follow, 5 no clear answer,
    6 check not better, 7 slow turn only (4 to 7: table of the slow turn stored), 8 failed (error 33, old table kept).
    Firmware before 2026-12-28 has only the slow turn and no layout: "unsupported".
    """
    d, answer = _calib_report(motor, ENCODER_REPORT_LAYOUT)
    if d is None:
        return answer
    return {"ok": True, "result": int(round(d[0])), "before_mdeg": d[1], "after_mdeg": d[2], "zero_deg": d[3], "zero_after_deg": d[4],
            "inertia_gcm2": d[5], "time_s": d[6], "max_error_deg": d[7], "second_try": d[10] > 0.5}


KNOB_ENCODER_REFINE = 45


def _set_encoder_refine(motor, on: bool) -> None:
    """−99 with the second stage (six turns each way) or only the slow turn (one revolution). RAM in the drive, on after every start."""
    _ripple_settings_cmd(motor, 61, KNOB_ENCODER_REFINE | (int(on) << 8))


def _ripple_settings_cmd(motor, code, packed=None):
    """0x6637 = code; packed (if given) rides on DEBUG1 for that write only."""
    prev = motor.get_debug_outputs()
    try:
        if packed is not None:
            motor.patch_debug_outputs({1: packed})
            time.sleep(0.08)
        motor.write_sdo(0x6637, 0x00, int(code), data_type="B")
        time.sleep(0.04)
    finally:
        if packed is not None and len(prev) >= 2:
            motor.patch_debug_outputs({1: prev[1]})


def _ripple_settings_set(motor, key, value):
    p = _RIPPLE_SETTINGS_BY_KEY.get(key)
    if p is None:
        raise ValueError(f"Unknown ripple setting: {key}")
    v = max(p["min"], min(p["max"], int(round(float(value)))))
    packed = (p["id"] & 0xFF) | ((v & 0xFFFFFF) << 8)
    if packed & 0x80000000:
        packed -= 1 << 32
    _ripple_settings_cmd(motor, 63, packed)


def _ripple_settings_state(motor) -> dict:
    vals = _ripple_settings_read(motor)
    if vals is None:
        return {"ok": False, "params": RIPPLE_SETTINGS_PARAMS,
                "error": "Ripple settings readback unavailable (calibration running, or firmware without 0x6637=63…65)"}
    return {"ok": True, "params": RIPPLE_SETTINGS_PARAMS, "values": vals}


def _ripple_settings_apply(motor, body: dict) -> dict:
    """POST body: {"defaults": bool, "values": {key: wire value}, "store": bool}. Order: defaults, values, store."""
    values = body.get("values") or {}
    for key in values:
        if key not in _RIPPLE_SETTINGS_BY_KEY:
            raise ValueError(f"Unknown ripple setting: {key}")
    if body.get("defaults"):
        _ripple_settings_cmd(motor, 65)
    for key, value in values.items():
        _ripple_settings_set(motor, key, value)
    if body.get("store"):
        _ripple_settings_cmd(motor, 64)
        time.sleep(0.06)  # flashData runs in the drive main loop
    return _ripple_settings_state(motor)


# Encoder LUT harmonic editor: original compact table per slave, so gains always act on the
# calibrated table and never compound. RAM only — EEPROM keeps the −99 result.
_ENC_HARM_MAX = 8
_enc_harm_original: dict[int, list[float]] = {}


def _enc_lut_harmonics(lut: list[float]) -> dict:
    n = len(lut)
    dc = sum(lut) / n
    out = []
    for k in range(1, _ENC_HARM_MAX + 1):
        c = sum(v * math.cos(2 * math.pi * k * i / n) for i, v in enumerate(lut)) * 2 / n
        s = sum(v * math.sin(2 * math.pi * k * i / n) for i, v in enumerate(lut)) * 2 / n
        amp = math.hypot(c, s)
        out.append({
            "k": k,
            "c": c,
            "s": s,
            "amp_inc": round(amp, 3),
            "amp_deg_mech": round(_inc14_to_deg(amp), 4),
            "amp_deg_el": round(_inc14_to_deg(amp) * 50, 2),
            "phase_deg": round(math.degrees(math.atan2(s, c)), 1),
        })
    return {"dc": dc, "harm": out}


def _enc_lut_scaled(lut: list[float], gains: dict[int, float], keep_dc: bool = True) -> list[int]:
    n = len(lut)
    h = _enc_lut_harmonics(lut)
    # Residual above H8 (int8 rounding) stays untouched.
    base = [v - h["dc"] for v in lut]
    for e in h["harm"]:
        base = [b - e["c"] * math.cos(2 * math.pi * e["k"] * i / n) - e["s"] * math.sin(2 * math.pi * e["k"] * i / n) for i, b in enumerate(base)]
    out = []
    for i in range(n):
        v = base[i] + (h["dc"] if keep_dc else 0.0)
        for e in h["harm"]:
            g = float(gains.get(e["k"], 1.0))
            v += g * (e["c"] * math.cos(2 * math.pi * e["k"] * i / n) + e["s"] * math.sin(2 * math.pi * e["k"] * i / n))
        out.append(max(-128, min(127, int(round(v)))))
    return out


def read_calibration_lut(motor, timeout_s: float = 0.9) -> dict:
    """Dump the encoder calibration table via firmware debug PDO mode 1.

    Compact 50-byte LUT: Tx[13]=index, Tx[14]=int8 correction (14-bit inc).
    Last calibration capture (RAM, cleared on reboot): Tx[8]=index 0..199,
    Tx[10..12]=forward / reverse / mean residual.
    """
    prev = list(getattr(motor, "_target_debug_outputs", None) or WEBUI_DEBUG_OUTPUTS)
    compact: dict[int, float] = {}
    capture: dict[int, tuple[float, float, float]] = {}
    valid = None
    lut_version = None
    lut_crc = None
    try:
        motor.set_debug_outputs([1, *prev[1:]] if len(prev) == 8 else [1, 0, 0, 0, 0, 0, 0, 0])
        deadline = time.monotonic() + timeout_s
        time.sleep(0.03)
        while time.monotonic() < deadline:
            st = motor.get_status() or {}
            dbg = st.get("debug_values")
            if dbg is None or len(dbg) < 16:
                time.sleep(0.001)
                continue
            # Mode 1 puts calibrationValid (0 or 1) in tx[15]. Other layouts
            # put a packed word there; accepting those fills the table with garbage.
            try:
                if abs(float(dbg[15])) > 1.5:
                    continue
            except (TypeError, ValueError):
                continue
            ci = int(round(float(dbg[8]))) % _CALIB_CAPTURE_N
            capture[ci] = (float(dbg[10]), float(dbg[11]), float(dbg[12]))
            li = int(round(float(dbg[13])))
            if 0 <= li < _CALIB_LUT_N:
                compact[li] = float(dbg[14])
            valid = int(round(float(dbg[15])))
            try:
                lut_version = int(round(float(dbg[3]))) & 0xFFFF
                lut_crc = int(round(float(dbg[4]))) & 0xFFFF
            except (TypeError, ValueError, OverflowError):
                pass
            if len(compact) >= _CALIB_LUT_N and len(capture) >= _CALIB_CAPTURE_N:
                break
            time.sleep(0.0005)
    finally:
        restore = list(WEBUI_DEBUG_OUTPUTS)
        if prev and int(prev[0]) != 1:
            restore = list(prev)
        motor.set_debug_outputs(restore)

    lut_from_pdo = len(compact) >= _CALIB_LUT_N
    lut = [0.0] * _CALIB_LUT_N
    if lut_from_pdo:
        for i, v in compact.items():
            lut[i] = v
    else:
        mix_ok = any(abs(v[2]) > 1e-6 for v in capture.values())
        if mix_ok:
            for block in range(_CALIB_LUT_N):
                pts = []
                for k in range(4):
                    sample = capture.get(block * 4 + k)
                    if sample is not None:
                        pts.append(sample[2])
                lut[block] = sum(pts) / len(pts) if pts else 0.0

    fwd = [0.0] * _CALIB_CAPTURE_N
    rev = [0.0] * _CALIB_CAPTURE_N
    mix = [0.0] * _CALIB_CAPTURE_N
    for i, (p, n, m) in capture.items():
        fwd[i], rev[i], mix[i] = p, n, m

    lut_deg = [_inc14_to_deg(v) for v in lut]
    peak = max((abs(v) for v in lut), default=0.0)
    nonempty = lut_from_pdo or any(abs(v) > 1e-6 for v in lut) or any(
        abs(v) > 1e-6 for v in mix
    )
    crc_calc = crc16_calib_lut(lut) if lut_from_pdo else None
    header_ok = lut_version is not None and lut_version > 0
    version_ok = header_ok and lut_version == _CALIB_LUT_VERSION
    crc_ok = (
        header_ok
        and crc_calc is not None
        and lut_crc is not None
        and crc_calc == lut_crc
    )
    return {
        "n": _CALIB_LUT_N,
        "lut": [round(v, 3) for v in lut],
        "lut_deg": [round(v, 4) for v in lut_deg],
        "angle_deg": [round(i * 360.0 / _CALIB_LUT_N, 3) for i in range(_CALIB_LUT_N)],
        "capture_n": _CALIB_CAPTURE_N,
        "capture_angle_deg": [
            round(i * 360.0 / _CALIB_CAPTURE_N, 3) for i in range(_CALIB_CAPTURE_N)
        ],
        "forward": [round(v, 3) for v in fwd],
        "reverse": [round(v, 3) for v in rev],
        "mean": [round(v, 3) for v in mix],
        "valid": valid,
        "peak_inc": round(peak, 3),
        "peak_deg": round(_inc14_to_deg(peak), 4),
        "lut_from_pdo": lut_from_pdo,
        "has_data": nonempty,
        "lut_version": lut_version,
        "lut_version_expected": _CALIB_LUT_VERSION,
        "lut_crc": lut_crc,
        "lut_crc_calc": crc_calc,
        "lut_crc_ok": crc_ok,
        "lut_version_ok": version_ok,
        "lut_header_ok": header_ok,
    }


_INSTALL_HINT = (
    "Install the optional test dependencies:  "
    "pip install hdrive-etc[tests]   "
    "(requires matplotlib and scipy)"
)


def _import_test(module_name):
    """Import a test module from the test_scripts/ directory."""
    import importlib
    if str(_TEST_SCRIPTS_DIR) not in sys.path:
        sys.path.insert(0, str(_TEST_SCRIPTS_DIR))
    if module_name in sys.modules:
        return importlib.reload(sys.modules[module_name])
    return __import__(module_name)


_LIFETIME_FIELDS = (
    ("over_voltage", 0x66A1, 0x01, "I"),
    ("over_temperature", 0x66A1, 0x02, "I"),
    ("driver_faults", 0x66A1, 0x03, "I"),
)


def _read_lifetime(m) -> dict:
    """Lifetime counters, production date and user name of one drive (None where the firmware lacks the object)."""
    from .drive_name import DRIVE_TYPES, format_yyyymmdd, read_drive_name, read_drive_type, read_hardware, read_revision_pins

    out = {}
    for key, index, sub, fmt in _LIFETIME_FIELDS:
        try:
            v = m.read_sdo(index, sub, data_type=fmt)
            out[key] = None if v is None else int(v)
        except Exception:
            out[key] = None
    try:
        out["manufacture_date"] = format_yyyymmdd(m.read_sdo(0x66F3, 0x00, data_type="I"))
    except Exception:
        out["manufacture_date"] = None
    try:
        out["drive_name"] = read_drive_name(m)
    except Exception:
        out["drive_name"] = None
    try:
        out["drive_type"] = DRIVE_TYPES.get(read_drive_type(m))
    except Exception:
        out["drive_type"] = None
    try:
        out["hw_version"], out["hw_revision"] = read_hardware(m)
    except Exception:
        out["hw_version"] = out["hw_revision"] = None
    try:
        out["hw_revision_pins"] = read_revision_pins(m)
    except Exception:
        out["hw_revision_pins"] = None
    return out


def _axes_stats_payload() -> dict:
    """Read-only snapshot of every daisy-chained drive (not just the UI axis), for dashboards.

    Hour counters and hour-log write counters come from CoE 0x66A0 (:3 power-ups, :4/:5 log writes, :6 log state; None on
    firmware without them). Error counters (0x66A1), production date (0x66F3), drive_name (0x66F4), drive_type and
    hw_version / hw_revision (0x66F5 / 0x66F6, "" = not set), hw_revision_pins (0x66F7, read from the board) likewise.
    Does not change the UI axis.
    """
    if not motor_bridge or not motor_bridge.connected:
        return {"ok": False, "connected": False, "axes": []}
    motors = dict(getattr(motor_bridge, "_motors", None) or {})
    meta = {a.get("index"): a for a in (getattr(motor_bridge, "_axes", None) or [])}
    axes = []
    for idx in sorted(motors):
        m = motors[idx]
        info = meta.get(idx) or {}
        row = {
            "index": idx,
            "label": info.get("label") or f"Axis {idx + 1}",
            "exercise": info.get("exercise") or "",
            "exercise_detail": info.get("exercise_detail") or "",
            "in_link": info.get("in_link"),
            "out_link": info.get("out_link"),
        }
        try:
            st = m.get_status() or {}
        except Exception:
            st = {}
        volt = st.get("voltage_v")
        row.update({
            "state": st.get("state_name"),
            "temp_c": st.get("temperature_c"),
            "voltage_v": volt if isinstance(volt, (int, float)) and 0.0 <= volt < 100.0 else None,
            "velocity": st.get("velocity"),
        })
        for key, sub in (("vs_s", 0x01), ("motor_on_s", 0x02), ("power_ups", 0x03), ("hour_log_writes_ok", 0x04), ("hour_log_writes_failed", 0x05), ("hour_log_state", 0x06)):
            try:
                row[key] = m.read_sdo(0x66A0, sub, data_type="I")
            except Exception:
                row[key] = None
        row.update(_read_lifetime(m))
        axes.append(row)
    comm = {}
    try:
        if motor_bridge.motor is not None:
            comm = motor_bridge.motor.get_comm_stats() or {}
    except Exception:
        pass
    return {"ok": True, "connected": True, "axes": axes, "comm": comm}


class _InfineonTorqueLimit:
    """A test must not raise 0x6072 of an Infineon drive (it is the current limit there) and leaves it as it was."""

    def __init__(self, motor, params):
        self._motor, self._params, self._old = motor, params, None

    def __enter__(self):
        if motor_bridge.is_infineon:
            self._old = int(self._motor.read_sdo(0x6072, 0x00, data_type="H") or 0)
            if self._old > 0:
                self._params["torque_limit"] = min(int(self._params.get("torque_limit", self._old)), self._old)
        return self._params

    def __exit__(self, *_):
        if self._old:
            self._motor.write_sdo(0x6072, 0x00, self._old, data_type="H")
            self._motor.trigger_parameter_calculation()


def run_step_response(motor, params: dict) -> dict:
    if _extension.busy():
        return {"error": _extension.busy()}
    try:
        mod = _import_test("test_step_response")
    except ImportError as e:
        return {"error": f"Missing dependency: {e}\n\n{_INSTALL_HINT}"}

    kind = str(params.get("kind", "position")).lower()
    if kind not in ("position", "velocity", "current"):
        kind = "position"
    if kind == "current" and motor_bridge.is_infineon:
        return {"error": "The HDrive-ETC has no current capture. Use position or velocity."}
    step_size = float(params.get("step_size", 180 if kind == "position" else 360 if kind == "velocity" else 400))
    record_time = float(params.get("record_time", 2000)) / 1000.0
    torque_limit = int(params.get("torque_limit", 300))
    inertia = int(params.get("inertia", 100))
    damping = int(params.get("damping", 50))
    bw_current = int(params.get("bw_current", 800))
    bw_speed = int(params.get("bw_speed", 50))
    bw_position = int(params.get("bw_position", 20))
    resistance = int(params.get("resistance") or 0)
    inductance = int(params.get("inductance") or 0)

    _test_abort.clear()
    with _test_lock:
        try:
            test = mod.StepResponseTest(motor, output_file="")
            test.STEP_SIZE = step_size
            test.CAPTURE_DURATION = record_time
            test.abort_event = _test_abort

            if resistance > 0:
                motor.write_sdo(0x6631, 0x00, resistance)
            if inductance > 0:
                motor.write_sdo(0x6632, 0x00, inductance)
            if kind == "current":
                motor.set_control_bandwidth(bw_current)
            else:
                motor.set_control_bandwidth(
                    bw_current,
                    bw_speed,
                    bw_position if kind == "position" else None,
                )
                motor.set_damping(damping)
                motor.set_rotor_inertia(inertia)
            motor.trigger_parameter_calculation()

            import numpy as np

            def _safe(v):
                if v is None:
                    return None
                f = float(v)
                return None if (np.isnan(f) or np.isinf(f)) else f

            if kind == "current":
                test.capture_current_step()
                motor.stop()
                motor.set_controlword(0x0006)
                if _test_abort.is_set():
                    return {"error": "Test aborted"}
                if len(test.id_mA) < 10:
                    return {"error": "No current-step data. Flash firmware that supports mode −15 / debug PDO 5."}
                target = test.id_ref_mA[-1] if test.id_ref_mA else step_size
                metrics = test.analyze_generic(test.id_mA, target, 20.0)
                return {
                    "kind": "current",
                    "timestamps": [round(t, 7) for t in test.timestamps],
                    "id_ref_mA": [round(v, 2) for v in test.id_ref_mA],
                    "id_mA": [round(v, 2) for v in test.id_mA],
                    "iq_mA": [round(v, 2) for v in test.iq_mA],
                    "sample_rate_hz": test.sample_rate_hz,
                    "metrics": {k: _safe(v) for k, v in (metrics or {}).items()},
                }

            if kind == "velocity":
                motor.write_sdo(0x6072, 0x00, torque_limit)
                motor.set_velocity(0)
                motor.set_mode(Mode.VELOCITY)
                motor.clear_controlword()
                time.sleep(0.15)
                test.capture_velocity_step()
                if _test_abort.is_set():
                    motor.stop()
                    motor.set_controlword(0x0006)
                    return {"error": "Test aborted"}
                if len(test.actual_velocities) == 0:
                    motor.stop()
                    motor.set_controlword(0x0006)
                    return {"error": "No velocity data captured"}
                metrics = test.analyze_generic(test.actual_velocities, float(step_size), 20.0)
                motor.stop()
                motor.set_controlword(0x0006)
                return {
                    "kind": "velocity",
                    "timestamps": [round(t, 6) for t in test.timestamps],
                    "target_velocities": [round(v, 3) for v in test.target_velocities],
                    "actual_velocities": [round(v, 3) for v in test.actual_velocities],
                    "metrics": {k: _safe(v) for k, v in (metrics or {}).items()},
                }

            # Hold the shaft where it is before enabling CSP. Otherwise 0x607A is
            # still 0 (or the last demand) and the motor travels there first.
            motor.hold_current_position()
            motor.set_mode(Mode.POSITION)
            motor.clear_controlword()
            motor.write_sdo(0x6072, 0x00, torque_limit)
            motor.hold_current_position()
            deadline = time.time() + 1.0
            while time.time() < deadline:
                if getattr(motor, "get_state_name", lambda: "")() == "operation_enabled":
                    break
                motor.hold_current_position()
                time.sleep(0.002)
            motor.hold_current_position()

            test.capture_step_response()

            if _test_abort.is_set():
                motor.stop()
                motor.set_controlword(0x0006)
                return {"error": "Test aborted"}

            if len(test.actual_positions) == 0:
                return {"error": "No position data captured"}

            metrics = test.analyze_step_response()
            motor.stop()
            motor.set_controlword(0x0006)

            return {
                "kind": "position",
                "timestamps": [round(t, 6) for t in test.timestamps],
                "target_positions": [round(p, 3) for p in test.target_positions],
                "actual_positions": [round(p, 3) for p in test.actual_positions],
                "velocities": [round(v, 3) for v in test.velocities],
                "metrics": {k: _safe(v) for k, v in (metrics or {}).items()},
            }
        except Exception as exc:
            motor.stop()
            motor.set_controlword(0x0006)
            import traceback
            return {"error": f"Test failed: {exc}\n{traceback.format_exc()[-500:]}"}


def run_bode_plot(motor, params: dict) -> dict:
    if _extension.busy():
        return {"error": _extension.busy()}
    try:
        mod = _import_test("test_frequency_response")
    except ImportError as e:
        return {"error": f"Missing dependency: {e}\n\n{_INSTALL_HINT}"}

    kind = str(params.get("kind", "position")).lower()
    if kind not in ("position", "velocity", "current"):
        kind = "position"
    if kind == "current" and motor_bridge.is_infineon:
        return {"error": "The HDrive-ETC has no current capture. Use position or velocity."}
    start_freq = float(params.get("start_freq", 5 if kind == "position" else 2 if kind == "velocity" else 50))
    stop_freq = float(params.get("stop_freq", 30 if kind == "position" else 80 if kind == "velocity" else 1500))
    amplitude = float(params.get("amplitude", 10 if kind == "position" else 360 if kind == "velocity" else 400))
    torque_limit = int(params.get("torque_limit", 300))
    inertia = int(params.get("inertia", 100))
    damping = int(params.get("damping", 50))
    bw_current = int(params.get("bw_current", 1000))
    bw_speed = int(params.get("bw_speed", 0))
    bw_position = int(params.get("bw_position", 30))
    min_start = 20.0 if kind == "current" else 0.2
    if start_freq < min_start:
        start_freq = min_start
    if stop_freq <= start_freq:
        stop_freq = start_freq * 2.0

    _test_abort.clear()
    with _test_lock:
        try:
            test = mod.FrequencyResponseTest(motor, output_file="")
            test._start_freq = start_freq
            test._stop_freq = stop_freq
            test.AMPLITUDE = amplitude
            test.kind = kind
            test.abort_event = _test_abort
            import numpy as np
            test.FREQUENCIES = np.logspace(
                np.log10(start_freq), np.log10(stop_freq), 20
            )

            if kind == "current":
                motor.set_control_bandwidth(bw_current)
            else:
                motor.set_control_bandwidth(
                    bw_current,
                    bw_speed,
                    bw_position if kind == "position" else None,
                )
                motor.set_damping(damping)
                motor.set_rotor_inertia(inertia)
            motor.trigger_parameter_calculation()

            if kind == "position":
                motor.hold_current_position()
                motor.set_mode(Mode.POSITION)
                motor.clear_controlword()
                motor.write_sdo(0x6072, 0x00, torque_limit)
                motor.hold_current_position()
                time.sleep(0.2)
                motor.hold_current_position()
            elif kind == "velocity":
                motor.set_velocity(0)
                motor.set_mode(Mode.VELOCITY)
                motor.clear_controlword()
                motor.write_sdo(0x6072, 0x00, torque_limit)
                time.sleep(0.2)

            test.run_frequency_sweep()

            if _test_abort.is_set():
                motor.stop()
                motor.set_controlword(0x0006)
                return {"error": "Test aborted"}

            if len(test.results) == 0:
                return {"error": "No frequency data captured"}

            analysis = test.analyze_results()
            motor.stop()
            motor.set_controlword(0x0006)

            def _safe(v):
                if v is None:
                    return None
                f = float(v)
                return None if (np.isnan(f) or np.isinf(f)) else f

            return {
                "kind": kind,
                "frequencies": [round(r["frequency"], 4) for r in test.results],
                "gains_db": [round(r["gain_db"], 3) for r in test.results],
                "phases_deg": [round(r["phase_deg"], 3) for r in test.results],
                "analysis": {k: _safe(v) for k, v in (analysis or {}).items()},
            }
        except Exception as exc:
            motor.stop()
            motor.set_controlword(0x0006)
            import traceback
            return {"error": f"Test failed: {exc}\n{traceback.format_exc()[-500:]}"}


def run_inertia_test(motor, params: dict) -> dict:
    if _extension.busy():
        return {"error": _extension.busy()}
    try:
        mod = _import_test("test_inertia_identification")
    except ImportError as e:
        return {"error": f"Missing dependency: {e}\n\n{_INSTALL_HINT}"}

    torque_mNm = int(params.get("torque_mNm", 200))
    duration_ms = float(params.get("duration_ms", 500))
    torque_limit = int(params.get("torque_limit", 2000))

    _test_abort.clear()
    with _test_lock:
        try:
            test = mod.InertiaIdentificationTest(motor, output_file="")
            test.TORQUE_MNM = torque_mNm
            test.CAPTURE_DURATION = duration_ms / 1000.0
            test.abort_event = _test_abort

            motor.write_sdo(0x6072, 0x00, torque_limit)
            motor.trigger_parameter_calculation()
            motor.set_torque(0)
            time.sleep(0.1)

            test.capture_acceleration()

            if _test_abort.is_set():
                motor.stop()
                motor.set_controlword(0x0006)
                return {"error": "Test aborted"}

            if len(test.timestamps) < 20 and not test._bursts:
                motor.stop()
                motor.set_controlword(0x0006)
                return {"error": "Too few samples of the acceleration. Set a shorter cycle time (EtherCAT Config, 1 ms or less) or a lower test torque."}

            metrics = test.analyze_inertia()
            motor.stop()
            motor.set_controlword(0x0006)

            trace = {
                "timestamps": [round(t, 6) for t in test.timestamps],
                "velocities": [round(v, 3) for v in test.velocities],
            }
            if metrics is None:
                peak = max((abs(v) for v in test.velocities), default=0.0)
                return {
                    **trace,
                    "metrics": None,
                    "error": test.fail_reason or (
                        f"Inertia analysis failed (peak {peak:.1f} RPM). "
                        "The shaft moved, but the acceleration fit was too noisy. "
                        "Try a higher test torque and a free shaft."
                    ),
                }

            return {**trace, "metrics": metrics}
        except Exception as exc:
            motor.stop()
            motor.set_controlword(0x0006)
            import traceback
            return {"error": f"Test failed: {exc}\n{traceback.format_exc()[-500:]}"}


def run_network_test(motor, params: dict) -> dict:
    if _extension.busy():
        return {"error": _extension.busy()}
    try:
        mod = _import_test("test_network_latency")
    except ImportError as e:
        return {"error": f"Missing dependency: {e}\n\n{_INSTALL_HINT}"}

    num_samples = int(params.get("num_samples", 5000))

    _test_abort.clear()
    with _test_lock:
        try:
            test = mod.NetworkLatencyTest(motor)
            test.NUM_SAMPLES = num_samples
            test.abort_event = _test_abort

            test.run_measurement()

            if _test_abort.is_set():
                return {"error": "Test aborted"}

            if len(test.latencies_ms) < 10:
                return {"error": "Insufficient data captured"}

            metrics = test.analyze()
            if metrics is None:
                return {"error": "Analysis failed"}

            return metrics
        except Exception as exc:
            import traceback
            return {"error": f"Test failed: {exc}\n{traceback.format_exc()[-500:]}"}


# ---------------------------------------------------------------------------
# HTTP Request Handler
# ---------------------------------------------------------------------------

motor_bridge: MotorBridge = None


_autotune_job = None
_autotune_guard = threading.Lock()


def _autotune_status() -> dict:
    """State of the run, or without one the last result that the drive still has."""
    if not motor_bridge.connected or not motor_bridge.motor:
        return {"ok": False, "error": "Not connected"}
    job = _autotune_job
    if job is not None and job.drive is motor_bridge.motor:
        return {"ok": True, **job.snapshot()}
    if not _test_lock.acquire(blocking=False):
        return {"ok": False, "error": "Another test is running."}
    try:
        report = autotune.read_report(motor_bridge.motor)
        if report is None:
            return {"ok": False, "unsupported": True, "error": autotune.UNSUPPORTED}
        values = autotune.read_values(motor_bridge.motor)
    finally:
        _test_lock.release()
    error = autotune.RESULT_TEXT.get(report["result"])
    return {"ok": True, "running": False, "error": error, "report": report, "before": None, "after": values}


def _autotune_start() -> dict:
    global _autotune_job
    if not motor_bridge.connected or not motor_bridge.motor:
        return {"error": "Not connected"}
    if _extension.busy():
        return {"error": _extension.busy()}
    if motor_bridge._calibrating:
        return {"error": "A calibration is running."}
    with _autotune_guard:
        job = autotune.AutotuneJob(motor_bridge.motor, lock=_test_lock)
        try:
            job.start()
        except autotune.AutotuneError as exc:
            return {"error": str(exc)}
        _autotune_job = job
    return {"ok": True, **job.snapshot()}


_SKIP_ADAPTERS = (
    "wi-fi", "wifi", "bluetooth", "loopback",
    "wi-fi direct", "wan miniport", "hyper-v",
    "vpn",
)

# tun/tap/wg/ppp are OpenVPN, WireGuard, and PPP VPN interfaces.
_SKIP_LINUX_IFACES = (
    "lo", "wlan", "wlp", "docker", "br-", "veth", "virbr",
    "tun", "tap", "wg", "ppp",
)


def _parse_coe_int(raw):
    """Parse a CoE index/subindex from int, decimal string, or 0x hex."""
    if raw is None or raw == "":
        return 0
    if isinstance(raw, bool):
        return int(raw)
    if isinstance(raw, int):
        return raw
    s = str(raw).strip()
    if not s:
        return 0
    if s.lower().startswith("0x") or s.lower().startswith("#x"):
        return int(s.replace("#", "0"), 16)
    return int(s, 10)


class HDriveRequestHandler(SimpleHTTPRequestHandler):
    """HTTP handler that serves the web GUI and proxies API calls to the motor."""

    def setup(self):
        super().setup()
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def end_headers(self):
        path = urlparse(getattr(self, "path", "") or "").path
        if path in ("/", "/index.html") or path.endswith(".html"):
            self.send_header("Cache-Control", "no-store")
        elif path.endswith((".js", ".css")):
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(_WEBGUI_DIR), **kwargs)

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        raw_query = parsed.query
        query = parse_qs(parsed.query)

        if path == "/api/adapters":
            try:
                adapters = HDriveETC.list_adapters()
                result = []
                for a in adapters:
                    name = a.name.decode("utf-8", errors="replace") if isinstance(a.name, bytes) else str(a.name)
                    desc = a.desc.decode("utf-8", errors="replace") if isinstance(a.desc, bytes) else str(a.desc)
                    name_l = name.lower()
                    desc_l = desc.lower()
                    if any(s in desc_l or s in name_l for s in _SKIP_ADAPTERS):
                        continue
                    if any(name_l.startswith(p) for p in _SKIP_LINUX_IFACES):
                        continue
                    result.append({"name": name, "desc": desc})
                self._send_json({
                    "adapters": result,
                    "current": motor_bridge._adapter,
                    "connected": motor_bridge.connected,
                })
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/connect":
            if motor_bridge.connected:
                self._send_json({"error": "Already connected. Disconnect first."})
                return
            try:
                adapter = query.get("adapter", [motor_bridge._adapter or ""])[0]
                slave = int(query.get("slave", [str(motor_bridge._slave_index)])[0])
                cycle = float(query.get("cycle", [str(motor_bridge._cycle_time_ms)])[0])
                motor_bridge.connect(adapter=adapter or None,
                                     slave_index=slave, cycle_time_ms=cycle)
                _extension.connected()
                self._send_json(motor_bridge.public_status())
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/select-axis":
            if not motor_bridge.connected:
                self._send_json({"error": "Not connected"})
                return
            try:
                slave = int(query.get("slave", [str(motor_bridge._slave_index)])[0])
                motor_bridge.select_axis(slave)
                self._send_json(motor_bridge.public_status())
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/disconnect":
            motor_bridge.disconnect()
            self._send_json({"ok": True})
            return

        if path == "/api/connection":
            self._send_json(motor_bridge.public_status())
            return

        if path == "/api/discover":
            adapter = query.get("adapter", [motor_bridge._adapter or ""])[0]
            if motor_bridge.connected:
                self._send_json({"error": "Disconnect first — discovery needs exclusive adapter access."})
                return
            try:
                slaves = EtherCATBus.discover(
                    adapter=adapter or None,
                    pdo_config_path=motor_bridge._pdo_config_path,
                )
                sync_pdo_topology(motor_bridge._pdo_config_path, slaves)
                links = {}
                if adapter and slaves:
                    try:
                        links = {
                            row["index"]: row
                            for row in read_port_links(adapter, len(slaves))
                        }
                    except OSError as exc:
                        print(f"[BUS] port link read failed: {exc}")
                for s in slaves:
                    s["is_hdrive"] = "hdrive" in (s.get("device_name") or s.get("name") or "").lower()
                    row = links.get(s.get("index"))
                    if row:
                        s["in_link"] = row["in_link"]
                        s["out_link"] = row["out_link"]
                self._send_json({"slaves": slaves, "adapter": adapter})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/pdo_config":
            cfg_path = motor_bridge._pdo_config_path
            if cfg_path and Path(cfg_path).exists():
                try:
                    raw = json.loads(Path(cfg_path).read_text(encoding="utf-8"))
                    self._send_json(raw)
                except Exception as exc:
                    self._send_json({"error": str(exc)})
            else:
                self._send_json({"default": {}, "slaves": {}})
            return

        if path == "/api/coe-dictionary":
            try:
                entries = load_catalog(infineon=motor_bridge.is_infineon)
                self._send_json({"ok": True, "count": len(entries), "objects": entries})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/param-integrity":
            self._send_json(param_integrity_status())
            return

        if _extension.get(self, path, query):
            return

        # Guard: motor-dependent endpoints need a connection
        if not motor_bridge.connected:
            if path.startswith("/api/"):
                self._send_json({"error": "Not connected. Use Network Config to connect first."})
                return
            if path == "/getData.cgi":
                if raw_query == "bin":
                    self._send_binary(b'\x00' * 112)
                elif raw_query == "nam":
                    self._send_text(motor_bridge._device_name or "")
                else:
                    self._send_text("not connected")
                return

        if self._refused_for_infineon(path):
            return

        if path == "/api/infineon/calibration":
            self._send_json(motor_bridge.infineon_calibration_status())
            return

        if path == "/getData.cgi" and raw_query == "bin":
            self._send_binary(motor_bridge.get_binary_telemetry())
            return

        if path == "/api/telemetry-stream":
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            try:
                next_t = time.perf_counter()
                while motor_bridge.connected:
                    self.wfile.write(motor_bridge.get_binary_telemetry())
                    self.wfile.flush()
                    next_t += _UI_PERIOD_S
                    delay = next_t - time.perf_counter()
                    if delay > 0:
                        time.sleep(delay)
                    else:
                        next_t = time.perf_counter()
            except (BrokenPipeError, ConnectionResetError,
                    ConnectionAbortedError, OSError):
                pass
            return

        if path == "/api/scope-stream":
            self._serve_scope_stream(query)
            return

        if path == "/api/scope/info":
            scope = getattr(motor_bridge.motor, "scope", None)
            if scope is None:
                self._send_json({"ok": False, "error": "Scope buffer not available."})
                return
            self._send_json({
                "ok": True,
                "newest": scope.newest,
                "capacity": scope.capacity,
                "rate_hz": scope.rate_hz(),
                "lost": scope.lost,
                "fw_time": scope.fw_time,
                "burst": bool(getattr(scope, "burst", False)),
                "record_size": _SCOPE_RECORD_SIZE,
                "channels": [{"key": k, "csv": c, "unit": u} for k, c, u in _SCOPE_CHANNELS],
            })
            return

        if path == "/api/scope.csv":
            self._serve_scope_csv(query)
            return

        if path == "/getData.cgi" and "obj" in query:
            try:
                index = int(query["obj"][0], 16)
                subindex = int(query.get("sub", ["0"])[0], 16)
                value = motor_bridge.read_object(index, subindex)
                self._send_text(str(value))
            except Exception as exc:
                self._send_text(f"error: {exc}", 500)
            return

        if path == "/getData.cgi" and raw_query == "objL":
            try:
                data = motor_bridge.read_all_objects()
                self._send_text(data)
            except Exception as exc:
                self._send_text(f"error: {exc}", 500)
            return

        if path == "/getData.cgi" and raw_query == "nam":
            name = motor_bridge._device_name or "HDrive-ETC"
            self._send_text(name)
            return

        if path == "/api/sdo":
            try:
                index = _parse_coe_int(query.get("index", ["0"])[0])
                sub = _parse_coe_int(query.get("sub", ["0"])[0])
                self._send_json(motor_bridge.read_coe_entry(index, sub))
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/status":
            self._send_json(motor_bridge.motor.get_status())
            return

        if path == "/api/homing":
            try:
                self._send_json(motor_bridge.homing_status())
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/lifetime":
            from .drive_name import DRIVE_TYPES

            # Lifetime counters of the UI axis (sidebar, polled every few seconds).
            if not motor_bridge or not motor_bridge.connected or motor_bridge.motor is None or _test_lock.locked():
                self._send_json({"ok": False})
                return
            try:
                life = _read_lifetime(motor_bridge.motor)
                if life["drive_type"] and life["drive_type"] != DRIVE_TYPES.get(motor_bridge._product_code):
                    motor_bridge._recompute_max_torque_mnm()  # type changed since the connect
                self._send_json({"ok": True, **life})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)})
            return

        if path == "/api/axes":
            self._send_json(_axes_stats_payload())
            return

        if path == "/api/comm_stats":
            self._send_json(motor_bridge.motor.get_comm_stats())
            return

        if path == "/api/calibrate":
            # Pulse STOP first: a finished session stays in that mode on
            # PDO 0x6060, so writing the same mode again would not call init().
            mode = Mode.CALIBRATION
            raw = (query.get("mode") or [None])[0]
            if raw not in (None, ""):
                try:
                    mode = int(raw)
                except (TypeError, ValueError):
                    self._send_json({"error": "invalid calibration mode"})
                    return
            if not is_calibration_cia_mode(mode):
                self._send_json({"error": "unknown calibration mode"})
                return
            if motor_bridge.is_infineon:
                try:
                    if mode != infineon.CALIBRATION_MODE:
                        raise CommunicationError("The Infineon drive has only the calibration −99, it does everything")
                    self._send_json(motor_bridge.start_infineon_calibration())
                except Exception as exc:
                    self._send_json({"error": str(exc)})
                return
            motor_bridge.motor.set_mode(Mode.STOP)
            time.sleep(0.15)
            short = (query.get("short") or [None])[0]
            if mode == -99 and short in ("0", "1"):
                try:
                    _set_encoder_refine(motor_bridge.motor, short == "0")
                except Exception as exc:
                    self._send_json({"error": f"Could not select the procedure: {exc}"})
                    return
            motor_bridge._calibrating = True
            motor_bridge._calib_seen_active = False
            motor_bridge._calib_seen_running = False
            # Mode 7 PDO: SM state in dbg[1] so the bridge can auto-STOP on SAVE/STOP.
            try:
                prev = list(motor_bridge.motor.get_debug_outputs() or WEBUI_DEBUG_OUTPUTS)
                motor_bridge.motor.set_debug_outputs([CALIB_DEBUG_MODE, *prev[1:7], prev[7] if len(prev) > 7 else 0])
            except Exception:
                pass
            motor_bridge.motor.set_mode(mode)
            motor_bridge.motor.clear_controlword()
            self._send_json({"ok": True, "mode": mode})
            return

        if path in ("/api/ripple_report", "/api/encoder_report"):
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"ok": False, "error": "Not connected"})
                return
            report = _ripple_report if path == "/api/ripple_report" else _encoder_report
            try:
                with _test_lock:
                    self._send_json(report(motor_bridge.motor))
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)})
            return

        if path == "/api/ripple_settings":
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"ok": False, "error": "Not connected"})
                return
            try:
                with _test_lock:
                    self._send_json(_ripple_settings_state(motor_bridge.motor))
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)})
            return

        if path == "/api/autotune":
            try:
                self._send_json(_autotune_status())
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)})
            return

        if path == "/api/calibration_lut":
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            try:
                with _test_lock:
                    self._send_json(read_calibration_lut(motor_bridge.motor))
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/torque_ripple_lut":
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            self._send_json(motor_bridge.torque_ripple_lut_json())
            return

        if path == "/api/erase_torque_ripple_lut":
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            try:
                motor_bridge.motor.erase_ripple_luts()
                self._send_json({"ok": True})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/erase_encoder_lut":
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            try:
                motor_bridge.motor.erase_encoder_lut()
                self._send_json({"ok": True})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/lab_knob":
            # Values this server last sent (knob id -> value); empty after connect.
            self._send_json({"ok": True, "values": {str(k): v for k, v in motor_bridge.lab_knobs.items()}})
            return

        if path == "/api/debug_outputs":
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            vals = motor_bridge.motor.get_debug_outputs()
            self._send_json({
                "values": vals,
                "debug4": vals[4] if len(vals) > 4 else 0,
                "debug5": vals[5] if len(vals) > 5 else 0,
                "debug6": vals[6] if len(vals) > 6 else 0,
                "debug7": vals[7] if len(vals) > 7 else 0,
            })
            return

        if path == "/api/abort_test":
            _test_abort.set()
            _extension.abort()
            if _autotune_job is not None:
                _autotune_job.abort()
            motor_bridge.motor.stop()
            motor_bridge.motor.set_controlword(0x0006)
            self._send_json({"ok": True})
            return

        if path == "/api/debug_mode":
            # Set TxPDO debug layout (DEBUG0). mode=5 → CurrentStepScope dump.
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            try:
                mode = int((query.get("mode") or ["4"])[0])
            except (TypeError, ValueError):
                self._send_json({"error": "invalid mode"})
                return
            try:
                motor_bridge.motor.patch_debug_outputs({0: mode})
                self._send_json({"ok": True, "mode": mode})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/current_scope_dump":
            # Poll debug PDO 5 until 1024 Id/Iq samples (after 0x6637=53 or mode −15).
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            try:
                timeout_s = float((query.get("timeout") or ["3"])[0])
            except (TypeError, ValueError):
                timeout_s = 3.0
            motor = motor_bridge.motor
            prev = list(getattr(motor, "_target_debug_outputs", None) or WEBUI_DEBUG_OUTPUTS)
            got = {}
            n = 1024
            fs = 20000.0
            try:
                motor.patch_debug_outputs({0: 5})
                deadline = time.time() + timeout_s
                while time.time() < deadline and len(got) < n:
                    dbg = motor.get_debug_values()
                    if not dbg or len(dbg) < 16:
                        time.sleep(0.001)
                        continue
                    try:
                        base = int(round(float(dbg[0])))
                        n = max(1, int(round(float(dbg[1]))))
                        fs = float(dbg[2]) or fs
                    except (TypeError, ValueError):
                        time.sleep(0.001)
                        continue
                    for k in range(4):
                        i = base + k
                        if 0 <= i < n and i not in got:
                            got[i] = (
                                float(dbg[4 + 3 * k]),
                                float(dbg[5 + 3 * k]),
                                float(dbg[6 + 3 * k]),
                            )
                    time.sleep(0.001)
            finally:
                try:
                    motor.patch_debug_outputs({0: int(prev[0]) if prev else WEBUI_DEBUG_MODE})
                except Exception:
                    pass
            id_ref, id_mA, iq_mA, t = [], [], [], []
            dt = 1.0 / fs if fs > 0 else 50e-6
            for i in range(n):
                if i not in got:
                    continue
                iref, i_d, i_q = got[i]
                t.append(round(i * dt, 7))
                id_ref.append(iref)
                id_mA.append(i_d)
                iq_mA.append(i_q)
            self._send_json(
                {
                    "ok": True,
                    "fs": fs,
                    "n": len(t),
                    "got": len(got),
                    "t": t,
                    "id_ref_mA": id_ref,
                    "id_mA": id_mA,
                    "iq_mA": iq_mA,
                }
            )
            return

        if path == "/api/run_step_response":
            try:
                params = {k: v[0] for k, v in query.items()}
                with _InfineonTorqueLimit(motor_bridge.motor, params) as params:
                    result = run_step_response(motor_bridge.motor, params)
                self._send_json(result)
            except Exception as exc:
                self._send_json({"error": f"Server error: {exc}"})
            return

        if path == "/api/run_bode_plot":
            try:
                params = {k: v[0] for k, v in query.items()}
                with _InfineonTorqueLimit(motor_bridge.motor, params) as params:
                    result = run_bode_plot(motor_bridge.motor, params)
                self._send_json(result)
            except Exception as exc:
                self._send_json({"error": f"Server error: {exc}"})
            return

        if path == "/api/run_inertia_test":
            try:
                params = {k: v[0] for k, v in query.items()}
                with _InfineonTorqueLimit(motor_bridge.motor, params) as params:
                    result = run_inertia_test(motor_bridge.motor, params)
                self._send_json(result)
            except Exception as exc:
                self._send_json({"error": f"Server error: {exc}"})
            return

        if path == "/api/run_network_test":
            try:
                params = {k: v[0] for k, v in query.items()}
                self._send_json(run_network_test(motor_bridge.motor, params))
            except Exception as exc:
                self._send_json({"error": f"Server error: {exc}"})
            return

        if path in ("/", "/index.html"):
            html = (_WEBGUI_DIR / "index.html").read_text(encoding="utf-8").replace("{{version}}", __version__)
            self._send_html(_extension.page(html))
            return
        super().do_GET()

    def do_POST(self):
        parsed = urlparse(self.path)
        path = parsed.path
        query = parse_qs(parsed.query)

        if self._refused_for_infineon(path):
            return

        if _extension.post(self, path, query):
            return

        if path == "/api/pdo_config":
            cfg_path = motor_bridge._pdo_config_path
            if not cfg_path:
                self._send_json({"error": "No PDO config path configured"})
                return
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = self.rfile.read(content_length).decode("utf-8")
                new_data = json.loads(body)

                existing = {}
                p = Path(cfg_path)
                if p.exists():
                    existing = json.loads(p.read_text(encoding="utf-8"))

                if "slaves" not in existing:
                    existing["slaves"] = {}
                for k, v in new_data.get("slaves", {}).items():
                    existing["slaves"][k] = v

                p.write_text(
                    json.dumps(existing, indent=2) + "\n", encoding="utf-8"
                )
                self._send_json({"ok": True, "path": str(p.resolve())})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if not motor_bridge.connected:
            self._send_json({"error": "Not connected. Use Network Config to connect first."})
            return

        if path == "/api/drive-name":
            from .drive_name import store_drive_name

            body = self._read_json_body()
            if not _test_lock.acquire(blocking=False):
                self._send_json({"error": "Another test is running"})
                return
            try:
                self._send_json(store_drive_name(motor_bridge.motor, body.get("name")))
            except Exception as exc:
                self._send_json({"error": str(exc)})
            finally:
                _test_lock.release()
            return

        if path == "/api/reset-fault":
            try:
                ok = motor_bridge.motor.reset_motor_error()
                motor_bridge.invalidate_error_code_603f_cache()
                self._send_json({"ok": True, "sdo_clear": ok})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/restart":
            try:
                if motor_bridge.is_infineon:
                    motor_bridge.check_infineon_store()
                motor_bridge.motor.restart()
                time.sleep(0.3)
                motor_bridge.disconnect()
                self._send_json({
                    "ok": True,
                    "note": "Drive is restarting. Reconnect after it boots.",
                })
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/coe-store":
            # CoE → OD (0x6637 = 1, wait until the drive consumed it), then store + reboot (0x6637 = 2).
            # Without the first step a value written by SDO (e.g. 0x60FE) never reaches the EEPROM record.
            try:
                if motor_bridge.is_infineon:
                    motor_bridge.check_infineon_store()
                motor = motor_bridge.motor
                motor.trigger_parameter_calculation()
                deadline = time.time() + 2.0
                while True:
                    time.sleep(0.05)
                    if int(motor.read_sdo(0x6637, 0x00, data_type="B")) == 0:
                        break
                    if time.time() > deadline:
                        raise RuntimeError("Drive did not take over the parameters (0x6637 = 1 not consumed)")
                motor.restart()
                time.sleep(0.3)
                motor_bridge.disconnect()
                self._send_json({
                    "ok": True,
                    "note": "Parameters saved to EEPROM. Drive is restarting. Reconnect after it boots.",
                })
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/factory-reset":
            try:
                motor_bridge.motor.factory_reset()
                time.sleep(0.3)
                motor_bridge.disconnect()
                self._send_json({
                    "ok": True,
                    "note": "Factory defaults saved. Drive is resetting — reconnect after it reboots.",
                })
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/config-export":
            try:
                self._send_json(motor_bridge.export_config())
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/config-import":
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = self.rfile.read(content_length).decode("utf-8")
                n = motor_bridge.import_config(json.loads(body))
                self._send_json({"ok": True, "written": n})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/firmware-update":
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                if content_length <= 0:
                    self._send_json({"error": "Empty firmware file"})
                    return
                if content_length > 2 * 1024 * 1024:
                    self._send_json({"error": "Firmware file too large (max 2 MiB)"})
                    return
                data = self.rfile.read(content_length)
                filename = query.get("filename", ["firmware.efw"])[0]
                if not str(filename).lower().endswith(".efw"):
                    self._send_json({"error": "Firmware file must be .efw"})
                    return
                result = motor_bridge.firmware_update(data, filename)
                self._send_json(result)
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/debug_outputs":
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(content_length) or b"{}")
                # debug0..7 aliases + channels{}; unknown keys → 400 (silent ignore broke sin probes).
                allowed = {"channels"} | {f"debug{i}" for i in range(8)}
                unknown = sorted(set(body.keys()) - allowed)
                if unknown:
                    self._send_json({"error": f"unknown keys: {', '.join(unknown)}", "allowed": sorted(allowed)})
                    return
                updates = {}
                for i in range(8):
                    key = f"debug{i}"
                    if key in body:
                        updates[i] = body[key]
                for key, val in (body.get("channels") or {}).items():
                    updates[int(key)] = val
                if not updates:
                    self._send_json({"error": "no debug0..7/channels"})
                    return
                out = motor_bridge.motor.patch_debug_outputs(updates)
                self._send_json({
                    "ok": True,
                    "values": out,
                    **{f"debug{i}": out[i] for i in range(8)},
                })
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/lab_knob":
            # Firmware RunoutLab knob (RAM only): DEBUG1 = id | int24 value << 8, then 0x6637 = 61.
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(content_length) or b"{}")
                knob_id = int(body["id"])
                value = int(round(float(body["value"])))
                if not 1 <= knob_id <= 255:
                    self._send_json({"error": "id must be 1..255"})
                    return
                packed = (knob_id & 0xFF) | ((value & 0xFFFFFF) << 8)
                if packed & 0x80000000:
                    packed -= 1 << 32
                m = motor_bridge.motor
                keep = list(m.get_debug_outputs())[1]
                m.patch_debug_outputs({1: packed})
                time.sleep(0.03)
                try:
                    motor_bridge.write_object(0x6637, 0, 61)
                    time.sleep(0.03)
                finally:
                    m.patch_debug_outputs({1: keep})
                motor_bridge.lab_knobs[knob_id] = value
                self._send_json({"ok": True, "id": knob_id, "value": value})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path in ("/api/autotune/start", "/api/autotune/abort"):
            try:
                if path.endswith("start"):
                    self._send_json(_autotune_start())
                else:
                    if _autotune_job is not None:
                        _autotune_job.abort()
                    self._send_json({"ok": True})
            except Exception as exc:
                self._send_json({"error": f"Server error: {exc}"})
            return

        if path == "/api/ripple_settings":
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"ok": False, "error": "Not connected"})
                return
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(content_length) or b"{}")
                with _test_lock:
                    self._send_json(_ripple_settings_apply(motor_bridge.motor, body))
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)})
            return

        if path == "/api/encoder_lut_harmonics":
            # body: {action: "snapshot"|"apply"|"restore", gains: {"1": 0.0, "2": 1.0, ...}}
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(content_length) or b"{}")
                action = body.get("action", "snapshot")
                m = motor_bridge.motor
                slave = int(getattr(m, "slave_index", 0))
                with _test_lock:
                    if action == "snapshot" or slave not in _enc_harm_original:
                        live = read_calibration_lut(m)
                        if not live.get("lut_from_pdo"):
                            self._send_json({"error": "could not read compact LUT from drive"})
                            return
                        if action == "snapshot" or slave not in _enc_harm_original:
                            _enc_harm_original[slave] = list(live["lut"])
                    orig = _enc_harm_original[slave]
                    if action == "restore":
                        new = [int(round(v)) for v in orig]
                        m.apply_encoder_compact_lut_ram(new)
                    elif action == "apply":
                        gains = {int(k): float(v) for k, v in (body.get("gains") or {}).items()}
                        new = _enc_lut_scaled(orig, gains)
                        m.apply_encoder_compact_lut_ram(new)
                    else:
                        new = None
                h_orig = _enc_lut_harmonics(orig)
                self._send_json({
                    "ok": True,
                    "slave": slave,
                    "action": action,
                    "original": orig,
                    "applied": new,
                    "harmonics": h_orig["harm"],
                    "applied_harmonics": _enc_lut_harmonics([float(v) for v in new])["harm"] if new else None,
                })
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/apply_encoder_lut":
            if not motor_bridge.connected or not motor_bridge.motor:
                self._send_json({"error": "Not connected"})
                return
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(content_length) or b"{}")
                lut = body.get("lut")
                if not isinstance(lut, list):
                    self._send_json({"error": "missing lut[] (50×int8 compact)"})
                    return
                self._send_json(motor_bridge.motor.apply_encoder_compact_lut_ram(lut))
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/sdo":
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(content_length) or b"{}")
                index = _parse_coe_int(body.get("index", 0))
                sub = _parse_coe_int(body.get("sub", 0))
                if "value" not in body:
                    self._send_json({"error": "missing value"})
                    return
                self._send_json(motor_bridge.write_coe_entry(index, sub, body["value"]))
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/homing":
            # {"action": "apply" | "start" | "stop", "params": {...raw CoE units...}}
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(content_length) or b"{}")
                action = body.get("action", "apply")
                if body.get("params"):
                    motor_bridge.homing_apply(body["params"])
                if action == "start":
                    motor_bridge.motor.start_homing()
                elif action == "stop":
                    motor_bridge.motor.stop_homing()
                self._send_json(motor_bridge.homing_status())
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/api/sdo-read":
            try:
                content_length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(content_length) or b"{}")
                items = body.get("entries") or []
                if len(items) > 400:
                    items = items[:400]
                results = []
                for item in items:
                    index = _parse_coe_int(item.get("index", 0))
                    sub = _parse_coe_int(item.get("sub", 0))
                    try:
                        results.append(motor_bridge.read_coe_entry(index, sub))
                    except Exception as exc:
                        results.append({
                            "ok": False,
                            "index": index,
                            "sub": sub,
                            "error": str(exc),
                        })
                self._send_json({"ok": True, "results": results})
            except Exception as exc:
                self._send_json({"error": str(exc)})
            return

        if path == "/writeTicket":
            content_length = int(self.headers.get("Content-Length", 0))
            body = self.rfile.read(content_length).decode("utf-8", errors="replace")

            if "<objWrite" in body:
                self._handle_obj_write(body)
                return
            if "<system" in body:
                self._handle_system_command(body)
                return
            self._send_text("ok")
            return

        self._send_text("not found", 404)

    def _refused_for_infineon(self, path) -> bool:
        """Functions the Infineon firmware does not have. Answers the request when it is refused."""
        if not motor_bridge.is_infineon or not infineon.blocked(path, _extension.infineon_blocked):
            return False
        self._send_json({"ok": False, "error": "Not available on the HDrive-ETC"})
        return True

    def _handle_obj_write(self, body):
        match = re.search(
            r'a="([\da-fA-F]+)"\s*b="([\da-fA-F]+)"\s*c="(-?[\d.]+)"(?:\s*rel="([01])")?',
            body,
        )
        if match:
            index = int(match.group(1), 16)
            subindex = int(match.group(2), 16)
            raw = float(match.group(3))
            relative = match.group(4) == "1"
            # 0x607A arrives in degrees with 0.1° resolution; keep the fraction
            # (set_position scales to 0.1° units). Everything else is integer.
            if index == 0x607A:
                value = {"value": raw, "relative": relative}
            else:
                value = int(raw)
            try:
                motor_bridge.write_object(index, subindex, value)
                self._send_text("ok")
            except Exception as exc:
                self._send_text(f"error: {exc}", 500)
        else:
            self._send_text("parse error", 400)

    def _handle_system_command(self, body):
        match = re.search(r'mode="(\d+)"', body)
        if match:
            mode = int(match.group(1))
            if mode == 4:
                try:
                    if motor_bridge.is_infineon:
                        motor_bridge.check_infineon_store()
                    motor_bridge.motor.write_sdo(0x6637, 0x00, 2)
                    self._send_text("ok")
                except Exception as exc:
                    self._send_text(f"error: {exc}", 500)
            else:
                self._send_text("ok")
        else:
            self._send_text("ok")

    # --- Full-rate scope (see scope.py) ---

    def _serve_scope_stream(self, query):
        """Binary stream of scope batches: STREAM_HEADER + n × ``RECORD_SIZE``-byte records.

        ``backlog=<s>`` first replays the last *s* seconds from the ring so the
        plot is filled at once; ``after=<n>`` continues right after sample *n*
        (reconnect without a gap) while that sample is still in the ring.  A batch is sent every ``_SCOPE_PERIOD_S``
        (header only when there are no new samples — doubles as keep-alive).
        """
        scope = getattr(motor_bridge.motor, "scope", None)
        if scope is None:
            self._send_json({"ok": False, "error": "Scope buffer not available."})
            return
        try:
            backlog = float(query.get("backlog", ["0"])[0])
        except (TypeError, ValueError):
            backlog = 0.0
        backlog = max(0.0, min(backlog, _SCOPE_BACKLOG_MAX_S))
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("X-Scope-Record-Size", str(_SCOPE_RECORD_SIZE))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        try:
            after_q = int(query.get("after", ["0"])[0])
        except (TypeError, ValueError):
            after_q = 0
        try:
            if 0 < after_q <= scope.newest and after_q >= scope.oldest - 1:
                after = after_q                  # seamless reconnect
            elif backlog > 0:
                first, _ = scope.last_seconds(backlog)
                after = first - 1
            else:
                after = scope.newest
            next_t = time.perf_counter()
            while motor_bridge.connected and getattr(motor_bridge.motor, "scope", None) is scope:
                first, data = scope.since(after, limit=_SCOPE_BATCH_MAX)
                count = len(data) // _SCOPE_RECORD_SIZE
                self.wfile.write(scope.stream_header(first, count) + data)
                self.wfile.flush()
                if count:
                    after = first + count - 1
                if count >= _SCOPE_BATCH_MAX:
                    next_t = time.perf_counter()
                    continue  # still catching up on backlog
                next_t += _SCOPE_PERIOD_S
                delay = next_t - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_t = time.perf_counter()
        except (BrokenPipeError, ConnectionResetError,
                ConnectionAbortedError, OSError):
            pass

    def _serve_scope_csv(self, query):
        """CSV download of the last ``seconds`` of full-rate scope samples."""
        scope = getattr(motor_bridge.motor, "scope", None)
        if scope is None:
            self._send_json({"ok": False, "error": "Scope buffer not available."})
            return

        def qf(key, default, lo, hi):
            try:
                v = float(query.get(key, [default])[0])
            except (TypeError, ValueError):
                v = float(default)
            if not math.isfinite(v):
                v = float(default)
            return max(lo, min(v, hi))

        seconds = qf("seconds", 10, 0.001, 3600)
        pole_pairs = qf("pp", 50, 1, 1000)
        excel = (query.get("excel", ["0"])[0] or "0").lower() in ("1", "true", "yes")
        _, data = scope.last_seconds(seconds)
        body = records_to_csv(data, pole_pairs=pole_pairs, decimal_comma=excel).encode("utf-8")
        name = time.strftime("hdrive-scope-%Y%m%d-%H%M%S.csv")
        self.send_response(200)
        self.send_header("Content-Type", "text/csv; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Content-Disposition", f'attachment; filename="{name}"')
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    # --- Response helpers ---

    def _send_text(self, text, code=200):
        self.send_response(code)
        self.send_header("Content-Type", "text/plain")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(text.encode("utf-8"))

    def _send_html(self, text):
        data = text.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _send_binary(self, data):
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def _send_download(self, path: Path):
        suffix = path.suffix.lower()
        ctype = {
            ".csv": "text/csv; charset=utf-8",
            ".json": "application/json; charset=utf-8",
            ".jsonl": "application/x-ndjson; charset=utf-8",
        }.get(suffix, "application/octet-stream")
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def _read_json_body(self):
        length = int(self.headers.get("Content-Length", 0))
        return json.loads(self.rfile.read(length) or b"{}")

    def _send_json(self, obj):
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(json.dumps(obj).encode("utf-8"))

    def log_message(self, format, *args):
        msg = str(args)
        if "/getData.cgi" in msg or "/api/telemetry-stream" in msg or "/api/scope-stream" in msg:
            return
        super().log_message(format, *args)


# In-house extension; the module object is handed over because "python -m" runs this file as __main__.
_extension = extension.load(sys.modules[__name__])


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    global motor_bridge

    parser = argparse.ArgumentParser(
        description="HDrive EtherCAT Web Server",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="Open http://localhost:<port> in your browser after starting.",
    )
    parser.add_argument("--adapter", type=str, default=None,
                        help="EtherCAT network adapter name/UID")
    parser.add_argument("--slave", type=int, default=None,
                        help="EtherCAT slave index")
    parser.add_argument("--cycle", type=float, default=None,
                        help="PDO cycle time in ms")
    parser.add_argument("--port", type=int, default=8081,
                        help="HTTP server port (default: 8081)")
    parser.add_argument("--pdo-config", type=str, default=None,
                        help="Path to ethercat_config.json (auto-detected if not set)")
    parser.add_argument("--list-adapters", action="store_true",
                        help="List available network adapters and exit")
    args = parser.parse_args()

    if os.name != "nt" and not linux_has_raw_socket_cap():
        print("\n  Error: EtherCAT needs CAP_NET_RAW (or root).")
        print('  Start with: sudo "$(command -v hdrive-web)"\n')
        if (_PKG_DIR.parent / "scripts" / "install_ethercat_caps.sh").exists():
            print("  Without sudo (one-time setup):\n")
            print("    bash scripts/install_ethercat_caps.sh")
            print("    ~/.local/share/hdrive-etc/python3-ethercat -m hdrive_etc.webserver\n")
        raise SystemExit(1)

    if args.list_adapters:
        print("Available network adapters:")
        for adapter in HDriveETC.list_adapters():
            name = adapter.name.decode("utf-8", errors="replace") if isinstance(adapter.name, bytes) else str(adapter.name)
            desc = adapter.desc.decode("utf-8", errors="replace") if isinstance(adapter.desc, bytes) else str(adapter.desc)
            print(f"  {desc}  ->  {name}")
        return

    pdo_path = args.pdo_config or _find_pdo_config()
    if not pdo_path:
        pdo_path = _new_pdo_config()
        print(f"Created default PDO config: {pdo_path}")
    else:
        print(f"PDO config: {pdo_path}")

    saved = _load_net_config(pdo_path)
    adapter = args.adapter if args.adapter is not None else saved["adapter"]
    slave = args.slave if args.slave is not None else saved["slave"]
    cycle = args.cycle if args.cycle is not None else saved["cycle_ms"]

    motor_bridge = MotorBridge(
        adapter=adapter,
        slave_index=slave,
        cycle_time_ms=cycle,
        pdo_config_path=pdo_path,
    )

    print(f"Connecting to HDrive on adapter {adapter}, "
          f"slave {slave}, cycle {cycle} ms ...")
    try:
        motor_bridge.connect()
    except Exception as exc:
        print(f"[WARN] Initial connection failed: {exc}")
        print("  -> The web GUI will start anyway. Use the Network Config tab to connect.\n")
        try:
            print("Available adapters:")
            for i, a in enumerate(HDriveETC.list_adapters()):
                print(f"  [{i}] {a.name} — {a.desc}")
        except Exception:
            pass

    _extension.connected()

    server = ThreadingHTTPServer(("0.0.0.0", args.port), HDriveRequestHandler)
    print(f"\nHDrive Web GUI running at http://localhost:{args.port}")
    print("Press Ctrl+C to stop.\n")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down ...")
    finally:
        motor_bridge.disconnect()
        server.server_close()


if __name__ == "__main__":
    main()
