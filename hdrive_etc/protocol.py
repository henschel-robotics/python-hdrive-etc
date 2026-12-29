"""
HDrive EtherCAT SDK — CiA 402 protocol and PDO encoding/decoding

This module contains HDrive-specific protocol logic:
- HDrive error codes
- TX/RX PDO encoding and decoding (HDrive frame layout)
- CiA 402 state machine

Generic PDO mapping functions (configure_pdo_mapping, load_pdo_config,
get_slave_pdo) are re-exported from ``ethercat_master`` for backward
compatibility.
"""

import re
import struct

from ethercat_master.pdo import (  # noqa: F401
    load_pdo_config,
    get_slave_pdo,
    configure_pdo_mapping,
)


# ---------------------------------------------------------------------------
# HDrive error codes (from firmware Error.h)
# ---------------------------------------------------------------------------

ERROR_CODES = {
    0: "No error",
    1: "Program error - Null pointer",
    15: "Position overflow/underflow",
    16: "Over temperature",
    17: "Under voltage",
    18: "Over voltage",
    19: "Over speed",
    20: "Positive software position limit",
    21: "Negative software position limit",
    22: "Negative limit switch triggered",
    23: "Positive limit switch triggered",
    24: "Following error (0x6065 / 0x6066)",
    25: "Limit switch timeout",
    26: "Position sensor error",
    27: "Power stage error",
    28: "Watchdog timeout",
    29: "Over current (motor phase)",
    30: "SPI position sensor error",
    31: "Calibration error",
    32: "Wrong ticket format",
    33: "Configuration error",
    34: "IP configuration error",
    35: "Configuration file wrong format",
    36: "Object not found in dictionary",
    37: "Hardware not compatible",
    38: "EtherCAT connection interrupted",
    39: "Processor fault, drive restarted",
    40: "CAN special command not found",
    50: "Limit switch minimum distance to end switch",
    51: "Motor mode not existing",
    52: "Wrong argument count in ticket",
    53: "Null pointer error",
    54: "Wrong path planner settings",
}


def error_message(code):
    """Return human-readable error message for an error code.

    Args:
        code: Error code integer (0 = no error), or ``None``.

    Returns:
        str: Descriptive message.
    """
    if code is None:
        return "Cannot read error code"
    return ERROR_CODES.get(code, f"Unknown error code: {code}")


# HDrive default PDO indices (includes debug channels)
DEFAULT_RX_PDO = [0x1600, 0x1605]
DEFAULT_TX_PDO = [0x1A00, 0x1A06, 0x1A07, 0x1A05]

# Firmware packed process-data sizes (HDrive17-ETC.c AxisData* structs)
PDO_1600_LEN = 16
PDO_1605_LEN = 32
PDO_1A00_LEN = 18
PDO_1A06_LEN = 16
PDO_1A05_LEN = 64
# 0x1A07: 10 kHz scope burst (firmware Common/ScopeBurst.h), 66 UDINT.
PDO_1A07_LEN = 264
SCOPE_BURST_SLOTS = 16
SCOPE_BURST_LAYOUT = 1
SCOPE_BURST_NO_VALUE = -32768
_BURST_HDR = struct.Struct("<IBBH")
_BURST_SAMPLE = struct.Struct("<if4h")

# DEBUG0 (RxPDO 0x1605[0]) selects the TxPDO 0x1A05 float layout.
# Mode 4 is the frozen Web UI dataset in firmware/main.cpp — do not change.
WEBUI_DEBUG_MODE = 4
WEBUI_DEBUG_OUTPUTS = (WEBUI_DEBUG_MODE, 0, 0, 0, 0, 0, 0, 0)
# Encoder calibration live snapshot (firmware case 7). tx[15] is this sentinel
# so it cannot collide with a CiA statusword (mode 4 uses [15] as 0x6041).
CALIB_DEBUG_MODE = 7
CALIB_DEBUG_SENTINEL = -7.0
CALIBRATION_CIA_MODES = (-99, -98, -97)
# DEBUG5…DEBUG7 stay 0: the current ISR reads no DEBUGx channel (PWM pattern, output lead,
# δ₀ are RunoutLab knobs 5 / 4 / 6, see /api/lab_knob).
WEBUI_DEBUG_OUTPUTS_TUNING = (
    WEBUI_DEBUG_MODE, 0, 0, 0, 100, 0, 0, 0,
)

# Mode-4 PDO [14] top byte: keeps the LUT dump a normal float (see firmware main.cpp).
TORQUE_RIPPLE_LUT_MARKER = 0x48
TORQUE_RIPPLE_LUT_HEADER_MARKER = 0x4B
HOST_COGGING_LUT_ACK_MARKER = 0x50
HOST_ENCODER_LUT_ACK_MARKER = 0x51
TORQUE_RIPPLE_LUT_VERSION = 1
ENCODER_COMPACT_LUT_N = 50
# HTTP [17] after Python decode: idx * stride + (int14 + bias). Exact in float32.
TORQUE_RIPPLE_LUT_STRIDE = 16384
TORQUE_RIPPLE_LUT_BIAS = 8192
TORQUE_RIPPLE_LUT_N = 1024


def decode_packed_lut_word(packed14: float):
    """Decode mode-4 PDO [14] into ``(marker, index, int14)`` or ``None``."""
    try:
        u14 = struct.unpack("<I", struct.pack("<f", float(packed14)))[0]
    except (TypeError, ValueError, OverflowError, struct.error):
        return None
    marker = (u14 >> 24) & 0xFF
    if marker not in (
        TORQUE_RIPPLE_LUT_MARKER,
        TORQUE_RIPPLE_LUT_HEADER_MARKER,
        HOST_COGGING_LUT_ACK_MARKER,
        HOST_ENCODER_LUT_ACK_MARKER,
    ):
        return None
    idx = (u14 >> 14) & 0x3FF
    raw = u14 & 0x3FFF
    if marker in (HOST_COGGING_LUT_ACK_MARKER, HOST_ENCODER_LUT_ACK_MARKER):
        # raw = unsigned written-bin count
        return marker, idx, raw
    if raw & 0x2000:
        raw -= 0x4000
    return marker, idx, raw


def decode_torque_ripple_lut_word(packed14: float):
    """Decode mode-4 PDO [14] cogging sample into ``(index, int14)`` or ``None``."""
    decoded = decode_packed_lut_word(packed14)
    if decoded is None or decoded[0] != TORQUE_RIPPLE_LUT_MARKER:
        return None
    idx, raw = decoded[1], decoded[2]
    return idx & (TORQUE_RIPPLE_LUT_N - 1), raw


def encode_torque_ripple_lut_http(idx: int, raw: int) -> float:
    """Pack LUT sample into HTTP float [17] (exact integer in float32)."""
    return float(idx * TORQUE_RIPPLE_LUT_STRIDE + (raw + TORQUE_RIPPLE_LUT_BIAS))

# CoE VISIBLE_STRING sizes: current 0x100A is 32, legacy firmware was 5.
_COE_VISIBLE_STRING_SIZES = (32, 16, 8, 5, 33, 64, None)
_COE_VERSION_RE = re.compile(r"^\d+\.\d+")
_COE_NAME_RE = re.compile(
    r"manufacturer|software version|hardware version|device name",
    re.IGNORECASE,
)


def decode_coe_visible_string(raw) -> str:
    """Decode a CoE VISIBLE_STRING SDO payload to printable ASCII."""
    if not raw:
        return ""
    if isinstance(raw, str):
        s = raw
    else:
        s = bytes(raw).decode("utf-8", errors="replace")
    s = s.split("\x00", 1)[0]
    s = "".join(ch if 32 <= ord(ch) <= 126 else " " for ch in s)
    return s.strip()


def sdo_read_visible_string(slave, index: int, subindex: int = 0) -> str:
    """Read CoE VISIBLE_STRING (0x1008 / 0x1009 / 0x100A).

    SSC objects often abort unless the SDO size matches the object length, so
    several sizes are tried. Version-like values (``2.2.0-hash``) win over the
    object name string some stacks return on an oversized upload.
    """
    best = ""
    best_score = 0
    for sz in _COE_VISIBLE_STRING_SIZES:
        try:
            raw = slave.sdo_read(index, subindex) if sz is None else slave.sdo_read(index, subindex, sz)
        except Exception:
            continue
        s = decode_coe_visible_string(raw)
        if not s or _COE_NAME_RE.search(s):
            continue
        score = (1000 + len(s)) if _COE_VERSION_RE.match(s) else len(s)
        if score > best_score:
            best, best_score = s, score
    return best


def ensure_hdrive_debug_pdos(rx_pdo, tx_pdo):
    """Always map Rx 0x1605 + Tx 0x1A05 / 0x1A06 / 0x1A07 next to the CiA 402 PDOs.

    0x1A00 mapping is never rewritten. 0x1A06 (ISR timing) is inserted after
    0x1A00 and 0x1A07 (10 kHz scope burst) before 0x1A05, so 0x1A05 stays at
    the tail of the SM3 image.  Firmware without 0x1A07 is handled by the
    master's PDO filter (the object does not exist → it is not assigned).
    """
    rx = list(rx_pdo or [])
    tx = list(tx_pdo or [])
    if not rx:
        rx = list(DEFAULT_RX_PDO)
    elif 0x1600 in rx and 0x1605 not in rx:
        rx.append(0x1605)
    if not tx:
        tx = list(DEFAULT_TX_PDO)
    else:
        if 0x1A00 in tx and 0x1A06 not in tx:
            tx.insert(tx.index(0x1A00) + 1, 0x1A06)
        if 0x1A00 in tx and 0x1A05 not in tx:
            tx.append(0x1A05)
        if 0x1A00 in tx and 0x1A07 not in tx:
            tx.insert(tx.index(0x1A05), 0x1A07)
    return rx, tx


# ---------------------------------------------------------------------------
# PDO encode / decode
# ---------------------------------------------------------------------------

def encode_tx_pdo(target_position, target_velocity, target_torque,
                  mode, control_word, debug_outputs=None, output_len=None):
    """Encode the outgoing (master -> slave) PDO frame.

    Layout:
        0x1600 — 16 bytes: position(i32), velocity(i32), torque(i16),
                           mode(i8), controlword(u16), pad(u8), pad(u16)
        0x1605 — 32 bytes: 8x INT32 debug outputs (DEBUG0 = web UI mode 4)

    *output_len* trims/pads to the mapped SM2 size so a 16-byte 0x1600-only
    map is not overwritten with a 48-byte buffer.
    """
    pdo_1600 = struct.pack(
        "<ii h b H B H",
        target_position,
        target_velocity,
        target_torque,
        mode,
        control_word,
        0,  # padding
        0,  # padding
    )

    if debug_outputs and len(debug_outputs) == 8:
        # Coerce to signed int32 — unsigned bit patterns from packed int16 pairs
        # (hi<<16)|lo can be > 2^31-1 and would raise struct.error, freezing TX.
        def _i32(v):
            u = int(v) & 0xFFFFFFFF
            return u - 0x100000000 if u >= 0x80000000 else u
        pdo_1605 = struct.pack("<8i", *(_i32(x) for x in debug_outputs))
    else:
        pdo_1605 = struct.pack("<8i", 0, 0, 0, 0, 0, 0, 0, 0)

    raw = pdo_1600 + pdo_1605
    if output_len is None:
        return raw
    if len(raw) < output_len:
        raw = raw + bytes(output_len - len(raw))
    return raw[:output_len]


def unpack_supply_volts(value):
    """Debug mode 4, slot [10] → ``(motor supply VP, logic supply VS)`` in V.

    The STM32 drive packs both as uint16 mV (VS low, VP high word) into the bits of the REAL32.
    The Infineon drive sends plain volts: VS is then ``None``.
    """
    if 1.0 <= value <= 80.0:
        return float(value), None
    bits = struct.unpack("<I", struct.pack("<f", value))[0]
    return (bits >> 16) * 0.001, (bits & 0xFFFF) * 0.001


def apply_webui_debug_fields(result):
    """Named V/T/derating from the frozen Web UI dataset (firmware mode 4).

    Indices match firmware ``main.cpp`` case ``kWebUiDebugMode`` — do not change.
    """
    dbg = result.get("debug_values")
    if not dbg or len(dbg) < 16:
        return
    vp, vs = unpack_supply_volts(float(dbg[10]))
    result["voltage_v"] = vp
    if vs is not None:
        result["voltage_logic_v"] = vs
    result["temperature_c"] = float(dbg[8])
    result["thermal_derating"] = float(dbg[5])


def is_calibration_cia_mode(mode) -> bool:
    """True for encoder LUT (−99), R/L ident (−98) or ripple (−97)."""
    try:
        m = int(mode)
    except (TypeError, ValueError):
        return False
    if m > 127:
        m -= 256
    return m in CALIBRATION_CIA_MODES


def is_calib_debug_pdo(dbg) -> bool:
    """True if TxPDO 0x1A05 is the encoder-calibration live snapshot (mode 7)."""
    try:
        return dbg is not None and len(dbg) >= 16 and abs(float(dbg[15]) - CALIB_DEBUG_SENTINEL) < 0.5
    except (TypeError, ValueError, IndexError):
        return False


def _vt_from_debug(dbg):
    """Voltage (V), PCB temperature (°C), thermal derating from 0x1A05.

    Firmware ``main.cpp`` debug modes (DEBUG0 via 0x1605):
      mode 4 (web UI, frozen): [10]=packed Vs/Vp mV, [8]=PCB °C, [5]=derating;
                               [7]=packed error|statusword, [15]=packed compact LUT
                               [14]=packed ripple LUT dump (0x48 cogging, 0x49/0x4A velocity CW/CCW,
                               0x4B header: idx 0=version, 1=CRC lo, 2=CRC hi, 3=valid)
      mode 2 (control tests):  [0]=systimer µs, [12]=U_dc V, [14]=PCB °C, [6]=derating
      mode 0:                  [11]=U_dc V, [13]=PCB °C
      mode 1:                  [1]=electronics °C, [5]=derating;
                               [3]=LUT header version, [4]=LUT header CRC-16;
                               [13]=LUT index 0..49, [14]=compact LUT int8, [15]=calibrationValid
      mode 5:                  current-step scope dump (Id_ref/Id/Iq @ 20 kHz)
      mode 6:                  inertia-ID scope dump (pos deg / rpm / tau_cmd mNm @ 2.5 kHz)
      mode 7:                  sensor calibration live snapshot (forced while CiA mode is −99);
                               [15]=CALIB_DEBUG_SENTINEL (−7)
    """
    t0 = float(dbg[0])
    if t0 > 10_000.0:
        return float(dbg[12]), float(dbg[14]), float(dbg[6])
    if 0.0 <= t0 <= 200.0 and 0.0 <= float(dbg[1]) <= 200.0:
        return None, float(dbg[1]), float(dbg[5])
    return float(dbg[11]), float(dbg[13]), 0.0


def _unpack_isr_timing(data, offset):
    """TxPDO 0x1A06: four UINT32 ns values (0x66B0–0x66B3). Convert to µs."""
    if offset < 0 or offset + PDO_1A06_LEN > len(data):
        return
    runtime_ns, runtime_max_ns, jitter_ns, jitter_max_ns = struct.unpack_from(
        "<4I", data, offset
    )
    if runtime_ns == 0 and jitter_ns == 0 and runtime_max_ns == 0 and jitter_max_ns == 0:
        return
    return {
        "isr_runtime_us": runtime_ns / 1000.0,
        "isr_runtime_max_us": runtime_max_ns / 1000.0,
        "isr_jitter_us": jitter_ns / 1000.0,
        "isr_jitter_max_us": jitter_max_ns / 1000.0,
    }


def decode_scope_burst(data, offset):
    """TxPDO 0x1A07 frame at *offset* → ``(seq, period_s, samples)`` or None.

    *samples* is a list of ``(pos_mdeg, speed_deg_s, iq_mA, id_mA, iqref_mA)``
    with raw int16 currents (``SCOPE_BURST_NO_VALUE`` = no FOC).  ``seq`` is
    the firmware sample number of the first sample (wraps at 2^32).
    """
    if offset < 0 or offset + PDO_1A07_LEN > len(data):
        return None
    seq, count, layout, period_10ns = _BURST_HDR.unpack_from(data, offset)
    if layout != SCOPE_BURST_LAYOUT or count > SCOPE_BURST_SLOTS or not 100 <= period_10ns <= 60000:
        return None
    base = offset + _BURST_HDR.size
    samples = [
        (pm, spd, iq, idd, iqr)
        for pm, spd, iq, idd, iqr, _spare in
        _BURST_SAMPLE.iter_unpack(memoryview(data)[base:base + count * _BURST_SAMPLE.size])
    ]
    return seq, period_10ns * 1e-8, samples


def decode_rx_pdo(data, debug_mode=None):
    """Decode the incoming (slave -> master) PDO frame.

    Layout:
        0x1A00 — 18 bytes: position(i32), velocity(i32), torque(i16),
                           statusword(u16), mode_display(i8), DIN, pad
                           (pad unused — do not change this mapping)
        0x1A06 — 16 bytes: ISR runtime / max / jitter / max (UINT32 ns)
        0x1A07 — 264 bytes: 10 kHz scope burst (optional, ``result["burst"]``)
        0x1A05 — 64 bytes: 16x REAL32 debug values (taken from the tail of
                           the SM3 image so 0x1A00 size mismatches still work)

    TwinCAT default SM3 is 0x1A00 only. 0x1A06 is optional.

    *debug_mode* is DEBUG0 (RxPDO 0x1605[0]).  Mode 4 is the frozen Web UI
    dataset; V/T/derating then come from fixed indices, not heuristics.
    """
    if not data:
        return None
    fmt_motor = "<ii hH b B B B H"
    n_1a00 = struct.calcsize(fmt_motor)
    if len(data) < 15:
        return None

    if len(data) >= n_1a00:
        (position, velocity, torque, status, mode_display,
         din1, din2, _pad8, _pad16) = struct.unpack_from(fmt_motor, data, 0)
    else:
        position, velocity, torque, status, mode_display, din1, din2 = (
            struct.unpack_from("<ii hH b B B", data, 0)
        )

    result = {
        "position": position * 0.1,
        "velocity": velocity,
        "torque": torque,
        "status": status,
        "mode_display": mode_display,
        "din1": din1,
        "din2": din2,
    }

    if len(data) >= PDO_1A05_LEN:
        dbg_off = len(data) - PDO_1A05_LEN
        dbg = struct.unpack_from("<16f", data, dbg_off)
        result["debug_values"] = dbg
        if is_calib_debug_pdo(dbg):
            pass
        elif debug_mode == WEBUI_DEBUG_MODE:
            apply_webui_debug_fields(result)
        else:
            volt, temp, derate = _vt_from_debug(dbg)
            if volt is not None:
                result["voltage_v"] = volt
            if temp is not None:
                result["temperature_c"] = temp
            if derate is not None:
                result["thermal_derating"] = derate
        mid = dbg_off - n_1a00
        burst = None
        if mid >= PDO_1A06_LEN + PDO_1A07_LEN:
            burst = decode_scope_burst(data, n_1a00 + PDO_1A06_LEN)
        elif mid >= PDO_1A07_LEN:
            burst = decode_scope_burst(data, n_1a00)
        if burst is not None:
            result["burst"] = burst
        if mid >= PDO_1A06_LEN and mid != PDO_1A07_LEN:
            timing = _unpack_isr_timing(data, n_1a00)
            if timing:
                result.update(timing)
    elif len(data) >= n_1a00 + PDO_1A06_LEN:
        timing = _unpack_isr_timing(data, n_1a00)
        if timing:
            result.update(timing)

    return result


# ---------------------------------------------------------------------------
# CiA 402 controlword commands (firmware Common/statemachine.h, IEC 61800)
# ---------------------------------------------------------------------------

CIA402_CW_FAULT_RESET = 0x0080  # CONTROLWORD_COMMAND_FAULTRESET / _MASK
CIA402_CW_SHUTDOWN = 0x0006  # CONTROLWORD_COMMAND_SHUTDOWN
CIA402_CW_SWITCH_ON = 0x0007  # CONTROLWORD_COMMAND_SWITCHON
CIA402_CW_ENABLE_OPERATION = 0x000F  # CONTROLWORD_COMMAND_ENABLEOPERATION
CIA402_CW_NEW_SETPOINT = 0x0010  # bit 4: new set-point (profile position)
CIA402_CW_ABS_REL = 0x0040  # bit 6: abs/rel (pp): 0 = absolute, 1 = relative to actual
CIA402_SW_TARGET_REACHED = 0x0400  # statusword bit 10
CIA402_SW_SETPOINT_ACK = 0x1000  # statusword bit 12: set-point acknowledge (pp mode)


# ---------------------------------------------------------------------------
# CiA 402 state machine
# ---------------------------------------------------------------------------

def cia402_state_from_status(status_word):
    """Decode the CiA 402 state name from a statusword value.

    Returns:
        str: One of ``"not_ready"``, ``"switch_on_disabled"``,
        ``"ready_to_switch_on"``, ``"switched_on"``,
        ``"operation_enabled"``, ``"quick_stop_active"``,
        ``"fault_reaction"``, ``"fault"``, or ``"unknown"``.
    """
    masked = status_word & 0x006F
    states = {
        0x0000: "not_ready",
        0x0040: "switch_on_disabled",
        0x0021: "ready_to_switch_on",
        0x0023: "switched_on",
        0x0027: "operation_enabled",
        0x0007: "quick_stop_active",
        0x000F: "fault_reaction",
        0x0008: "fault",
    }
    return states.get(masked, "unknown")


def next_control_word(state):
    """Return the next controlword to advance the CiA 402 state machine.

    Sequence: ``0x0080`` (fault reset) in fault states, then
    ``0x0006`` (shutdown) -> ``0x0007`` (switch on) ->
    ``0x000F`` (enable operation).
    """
    if state in ("fault", "fault_reaction"):
        return 0x0080
    if state in ("not_ready", "switch_on_disabled"):
        return 0x0006
    if state == "ready_to_switch_on":
        return 0x0007
    if state in ("switched_on", "operation_enabled"):
        return 0x000F
    return 0x0006
