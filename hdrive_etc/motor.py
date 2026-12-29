"""
HDrive EtherCAT SDK — Main motor control class

Provides :class:`HDriveETC`, the high-level API for controlling
Henschel Robotics HDrive servo motors over EtherCAT (via PySOEM).

Can be used standalone (creates its own bus internally) or attached
to a shared :class:`EtherCATBus` for multi-slave setups.
"""

import inspect
import json
import struct
import threading
import time
from pathlib import Path

import pysoem

from .bus import EtherCATBus, write_output
from .exceptions import ConnectionError, CommunicationError
from .scope import ScopeRing
from .protocol import (
    CIA402_CW_ABS_REL,
    CIA402_CW_ENABLE_OPERATION,
    CIA402_CW_FAULT_RESET,
    CIA402_CW_NEW_SETPOINT,
    CIA402_CW_SHUTDOWN,
    CIA402_CW_SWITCH_ON,
    CIA402_SW_SETPOINT_ACK,
    configure_pdo_mapping,
    decode_rx_pdo,
    encode_tx_pdo,
    ensure_hdrive_debug_pdos,
    cia402_state_from_status,
    next_control_word,
    error_message,
    ERROR_CODES,
    is_calib_debug_pdo,
    WEBUI_DEBUG_OUTPUTS,
    TORQUE_RIPPLE_LUT_N,
    TORQUE_RIPPLE_LUT_MARKER,
    TORQUE_RIPPLE_LUT_HEADER_MARKER,
    HOST_COGGING_LUT_ACK_MARKER,
    HOST_ENCODER_LUT_ACK_MARKER,
    TORQUE_RIPPLE_LUT_VERSION,
    ENCODER_COMPACT_LUT_N,
    decode_packed_lut_word,
)

# Profile Position new set-point handshake (Control Word bit 4 <-> Status Word bit 12).
PP_SETPOINT_DEBOUNCE_S = 0.12  # settle time after the last set_position() before the pulse
PP_SETPOINT_MIN_LOW_S = 0.002  # minimum time bit 4 is held low before a rising edge
HOMING_ARM_S = 0.05  # mode 6 must be active this long with bit 4 low before the start edge
PP_SETPOINT_LOW_TIMEOUT_S = 1.0  # give up waiting for ack = 0 (drive not in pp / no frames)
PP_SETPOINT_ACK_TIMEOUT_S = 2.0  # give up waiting for ack = 1 and retry the edge
PP_SETPOINT_MAX_RETRIES = 3

# Mailbox (SDO/FoE) lock, shared by every bus as ``reconnect_lock``. The bus holds it while it
# closes and rebuilds the SOEM master, and close() waits for it; a mailbox call into a master that is being torn down is a
# use-after-free in native code and kills the whole process (segfault on link loss or disconnect).
MAILBOX_LOCK = threading.RLock()


TRIGGER_OBJ = 0x6637
PUBLIC_TRIGGERS = frozenset((0, 1, 2, 3, 4, 100))  # recalculate, store + reset, factory reset, position := 0, clear error
PASSWORD_OBJ = 0x66F8  # STRING(8): write the password, reads "granted" until the drive restarts
PASSWORD = b"1291"
PASSWORD_MODES = frozenset((-99, -98, -97, -95))  # calibrations and autotuning in 0x6060, locked like the special commands of 0x6637


def _needs_password(index, subindex, data):
    return index == TRIGGER_OBJ and subindex == 0 and bool(data) and int.from_bytes(data, "little") not in PUBLIC_TRIGGERS


class _GuardedSlave:
    """SOEM slave whose mailbox calls run under :data:`MAILBOX_LOCK` on a live master only.

    The drive refuses the special commands of 0x6637 without the password. It is sent right before each of them,
    so a drive restart or a wrong password written by hand does not matter.
    """

    _MAILBOX = frozenset(("sdo_read", "sdo_write", "foe_read", "foe_write"))

    def __init__(self, slave, alive):
        object.__setattr__(self, "_slave", slave)
        object.__setattr__(self, "_alive", alive)

    def __getattr__(self, name):
        attr = getattr(self._slave, name)
        if name not in self._MAILBOX:
            return attr

        def call(*args, **kwargs):
            with MAILBOX_LOCK:
                if not self._alive():
                    raise CommunicationError("EtherCAT master closed or reconnecting")
                if name == "sdo_write" and len(args) >= 3 and _needs_password(*args[:3]):
                    try:
                        attr(PASSWORD_OBJ, 0, PASSWORD.ljust(8, b"\x00"))
                    except Exception:
                        pass  # firmware without 0x66F8: nothing is locked. Otherwise the command itself is refused.
                return attr(*args, **kwargs)

        return call

    def __setattr__(self, name, value):
        setattr(self._slave, name, value)


class _GuardedMaster:
    """View of the bus master that hands out :class:`_GuardedSlave` objects.

    A view taken before a reconnect or a disconnect stays bound to the old master and refuses
    mailbox calls instead of touching freed SOEM state.
    """

    def __init__(self, bus, master):
        object.__setattr__(self, "_master", master)
        object.__setattr__(self, "_alive", lambda: bus.mailbox_ready(master))

    @property
    def slaves(self):
        # Not cached: during a reconnect the new master exists before config_init() fills its slaves.
        return [_GuardedSlave(s, self._alive) for s in self._master.slaves]

    def __getattr__(self, name):
        return getattr(self._master, name)

    def __setattr__(self, name, value):
        setattr(self._master, name, value)


class Mode:
    """CiA 402 operation-mode constants.

    Use these with :meth:`HDriveETC.set_mode`.
    """

    POSITION = 8
    """Cyclic synchronous position mode (CSP)."""

    VELOCITY = 2
    """Cyclic synchronous velocity / (CSV) mode."""

    STEPPER = -3
    """VELOCITY teppermotor mode."""

    TORQUE = 4
    """Cyclic synchronous torque mode (CST)."""

    PROFILE_POSITION = 1
    """Profile position mode."""

    PROFILE_VELOCITY = 3
    """Profile velocity mode."""

    CALIBRATION = -99
    """Encoder LUT calibration (homing + compact 50-point table)."""

    CALIBRATION_RL = -98
    """Phase-current offset + R/L identification."""

    CALIBRATION_RIPPLE = -97
    """Torque / velocity ripple LUT capture."""

    AUTOTUNE = -95
    """Autotuning: inertia, notch filters and bandwidth, see :mod:`hdrive_etc.autotune`."""

    CURRENT_STEP = -15
    """Firmware current-loop step (Id), captured at PWM rate."""

    TORQUE_SPEEDLIMIT = -5
    """Drive to torque: travel at |0x60FF| until the load stalls the shaft, then push with 0x6071 (SW bit 10 = reached)."""

    HOMING = 6
    """Hard-stop homing (CiA 402 hm): method 0x6098, started by Control Word bit 4."""

    HOMING_NEG_ADVANCED = 15
    """Negative limit switch, advanced (to encoder index)."""

    HOMING_POS_ADVANCED = 16
    """Positive limit switch, advanced (to encoder index)."""

    HOMING_NEG_SIMPLE = 17
    """Negative limit switch, simple (offset at switch)."""

    HOMING_POS_SIMPLE = 18
    """Positive limit switch, simple (offset at switch)."""

    HOMING_DONE = 20
    """Limit-switch homing finished."""

    STOP = 0
    """Motor disabled / stopped."""


class Error:
    """HDrive error codes (mirrors firmware ``Error.h``)."""

    PROGRAM_ERROR_NULL_POINTER = 1
    POSITION_OVER_OR_UNDERFLOW = 15
    OVER_TEMPERATURE = 16
    UNDER_VOLTAGE = 17
    OVER_VOLTAGE = 18
    OVER_SPEED = 19
    POSITIVE_SOFTWARE_POSITION_LIMIT = 20
    NEGATIVE_SOFTWARE_POSITION_LIMIT = 21
    NEGATIVE_LIMIT_SWITCH_TRIGGERED = 22
    POSITIVE_LIMIT_SWITCH_TRIGGERED = 23
    LIMIT_SWITCH_TIMEOUT = 25
    POS_SENSOR_ERROR = 26
    POWER_STAGE_ERROR = 27
    WATCHDOG_TIMEOUT = 28
    SPI_POS_SENSOR_ERROR = 30
    CALIB_ERROR = 31
    WRONG_TICKET_FORMAT = 32
    CONFIGURATION_ERROR = 33
    IP_CONFIGURATION_ERROR = 34
    CONFIGURATION_FILE_WRONG_FORMAT = 35
    OBJECT_NOT_FOUND_IN_DICTIONARY = 36
    HARDWARE_NOT_COMPATIBLE = 37
    ETHERCAT_CONNECTION_INTERRUPTED = 38
    CAN_SPECIAL_COMMAND_NOT_FOUND = 40
    LIMIT_SWITCH_MIN_DISTANCE_TO_END_SWITCH = 50
    MOTOR_MODE_NOT_EXISTING = 51
    WRONG_ARGUMENT_COUNT_IN_TICKET = 52
    NULL_POINTER_ERROR = 53
    WRONG_PATH_PLANNER_SETTINGS = 54


class HDriveETC:
    """Control an HDrive servo motor over EtherCAT.

    **Standalone mode**: pass ``adapter`` (name/UID string) and
    ``cycle_time_ms`` — a private :class:`EtherCATBus` is created
    automatically.

    **Shared-bus mode**: pass a pre-created :class:`EtherCATBus` via the
    *bus* parameter.  The motor registers itself with the bus and
    participates in the shared PDO cycle.

    Args:
        adapter: Network-adapter name/UID string (standalone mode).
        slave_index: EtherCAT slave index (usually ``0``).
        cycle_time_ms: PDO update cycle time in milliseconds (standalone).
        bus: Optional :class:`EtherCATBus` to share with other slaves.
        realtime: When ``False`` (web GUI), use a sleep-based bus loop
            capped at 4 kHz instead of a sub-millisecond busy-wait.
            Scripts keep the default ``True``.

    Example (standalone)::

        with HDriveETC(adapter=r"\\Device\\NPF_{...}") as motor:
            motor.set_mode(Mode.TORQUE)
            motor.enable()
            motor.set_torque(200)
            time.sleep(2)
            motor.stop()

    Example (shared bus)::

        bus = EtherCATBus(adapter=r"\\Device\\NPF_{...}", cycle_time_ms=1)
        motor0 = HDriveETC(slave_index=0, bus=bus)
        motor1 = HDriveETC(slave_index=1, bus=bus)
        bus.open()
        # ... control motor0 and motor1 ...
        bus.close()
    """

    def __init__(self, adapter=None, slave_index=0, cycle_time_ms=10,
                 bus=None, pdo_config_path=None, realtime=True, auto_enable=True):
        self._pdo_config_path = pdo_config_path
        self._realtime = bool(realtime)

        if pdo_config_path:
            net = self._read_network_config(pdo_config_path)
            if adapter is None and net.get("adapter"):
                adapter = net["adapter"]
            if cycle_time_ms == 10 and net.get("cycle_ms"):
                cycle_time_ms = float(net["cycle_ms"])

        self.adapter = adapter
        self.slave_index = slave_index
        self.cycle_time = cycle_time_ms / 1000.0

        # EtherCAT receive timeout: 2x cycle time (microseconds)
        self.rx_timeout_us = int(float(cycle_time_ms) * 2000)

        # Bus reference
        self._bus = bus
        self._owns_bus = bus is None

        # Legacy attributes for backward compat
        self.master = None
        self._guarded_master = None

        self._lock = threading.Lock()
        self._state = {}

        # Communication statistics (used when bus is shared)
        self._comm_ok_count = 0
        self._comm_error_count = 0
        self._actual_wkc = 0
        self._last_wkc = 0

        # Cycle timing statistics
        self._cycle_time_min = float("inf")
        self._cycle_time_max = 0.0
        self._cycle_time_sum = 0.0
        self._last_cycle_time = None

        # Unique incoming PDO payloads (motor process-data updates)
        self._last_rx_raw = None
        self._motor_pdo_n = 0
        self._capture_n0 = 0
        self._capture_t0 = time.perf_counter()
        self._capture_hz = 0.0
        # Every received PDO sample (full rate) for the GUI scope / CSV export.
        self.scope = ScopeRing()

        self._torque_lut = [None] * TORQUE_RIPPLE_LUT_N
        self._torque_lut_filled = 0
        self._ripple_lut_version = None
        self._ripple_lut_crc_lo = 0
        self._ripple_lut_crc = None
        self._ripple_lut_valid = None
        self._host_cog_ack_base = -1
        self._host_cog_written = 0
        self._host_enc_ack_base = -1
        self._host_enc_written = 0

        # Auto-reconnect (only meaningful in standalone mode)
        self.auto_reconnect = True
        self._reconnecting = threading.Event()

        # Setpoints (thread-safe via lock)
        self._target_position = 0
        self._target_velocity = 0
        self._target_torque = 0
        self._target_mode = Mode.STOP
        self._target_debug_outputs = WEBUI_DEBUG_OUTPUTS
        self._manual_controlword = 0x0006
        self._auto_enable = self._armed = bool(auto_enable)  # armed: the next set_mode() switches on
        self._enable_due = False
        self._position_set = False
        self._cia_recovery = None  # dict: CiA 402 fault-reset + enable sequence (PDO-driven)
        self._hold_after_fault = False
        self._fault_reset_edge_sent = False  # one-shot CW bit7 while in fault

        # PDO loop internal state — shutdown until enable()/clear_controlword()
        self._control_word = 0x0006
        self._tx_cache_key = None
        self._tx_cache = None

        # Profile Position (mode 1): CiA 402 new set-point handshake.
        # Firmware latches 0x607A only on a rising edge of Control Word bit 4.
        # Slider drag fires many set_position() calls — debounce, then one clean
        # low→high pulse. The pulse is closed-loop on Status Word bit 12
        # (set-point acknowledge): bit 4 stays low until ack is 0, high until
        # ack is 1, then low again until ack is 0. A fixed-length pulse was lost
        # whenever SDO/mailbox traffic stalled the process-data thread for a
        # few ms (the GUI polls SDOs every second) — the drive never saw the edge.
        self._pp_setpoint_phase = None  # None | "low" | "high" | "release"
        # Hard-stop homing (mode 6): bit 4 rises once the drive shows mode 6 (the first
        # control word after mode entry is only sampled, never an edge) and stays high
        # while homing runs; dropping it interrupts the search.
        self._homing_request = None  # None | "arm" | "run"
        self._homing_t0 = None
        self._pp_setpoint_due = None  # monotonic time when debounce expires
        self._pp_phase_t0 = 0.0  # monotonic time the current phase was entered
        self._pp_retries = 0  # rising edges sent without an acknowledge
        self._pp_relative = False  # CW bit 6 during the next bit-4 handshake

        if bus is not None:
            bus.register_slave(self)

    @staticmethod
    def _read_network_config(pdo_config_path):
        """Read the 'network' section from an ethercat_config.json file."""
        try:
            raw = json.loads(Path(pdo_config_path).read_text(encoding="utf-8"))
            return raw.get("network", {})
        except Exception:
            return {}

    # ------------------------------------------------------------------
    # Slave-handle interface (called by EtherCATBus)
    # ------------------------------------------------------------------

    def configure(self, pysoem_slave, rx_pdo=None, tx_pdo=None):
        """Called by the bus during config_init to set up PDO mapping."""
        rx, tx = ensure_hdrive_debug_pdos(rx_pdo, tx_pdo)
        configure_pdo_mapping(pysoem_slave, rx_pdo=rx, tx_pdo=tx)

    def seed_tx(self, pysoem_slave):
        """Seed the TX output buffer: STOP + CiA shutdown (never enable here)."""
        with self._lock:
            mode = self._target_mode
            cw = (self._manual_controlword if self._manual_controlword is not None
                  else self._control_word)
            dbg = self._target_debug_outputs
            pos = self._target_position
            vel = self._target_velocity
            trq = self._target_torque
        out_len = len(pysoem_slave.output) if pysoem_slave.output else None
        tx_init = encode_tx_pdo(
            pos, vel, trq, mode, cw,
            dbg, output_len=out_len,
        )
        pysoem_slave.output = tx_init

    def pdo_update(self, master, reconnecting):
        """Called every PDO cycle by the bus to decode RX and encode TX."""
        if reconnecting.is_set():
            return

        slave = master.slaves[self.slave_index]
        rx_raw = bytes(slave.input or b"")
        # The bus thread receives without a lock: a copy taken meanwhile can mix two frames. Read until two copies match.
        for _ in range(3):
            again = bytes(slave.input or b"")
            if again == rx_raw:
                break
            rx_raw = again
        state = None
        if rx_raw and rx_raw != self._last_rx_raw:
            self._last_rx_raw = rx_raw
            self._motor_pdo_n += 1
            debug_mode = self._target_debug_outputs[0] if self._target_debug_outputs else None
            rx = decode_rx_pdo(rx_raw, debug_mode=debug_mode)
            if rx:
                try:
                    self.scope.push_rx(time.perf_counter(), rx, debug_mode)
                except Exception:
                    pass  # never let the scope buffer break the PDO cycle
                state = cia402_state_from_status(rx["status"])
                with self._lock:
                    self._state.update(rx)
                    self._state["state_name"] = state
                    dbg = rx.get("debug_values")
                    if dbg is not None and len(dbg) > 14:
                        self._ingest_ripple_lut_word_locked(dbg[14])

        with self._lock:
            if state is None:
                state = self._state.get("state_name") or cia402_state_from_status(
                    self._state.get("status", 0)
                )
            if self._enable_due and self._motor_pdo_n:
                self._enable_due = False
                if self._target_mode in (Mode.POSITION, Mode.PROFILE_POSITION) and not self._position_set:
                    self._target_position = int(round(float(self._state.get("position", 0) or 0) * 10.0))  # no target yet: stay
                self._manual_controlword = None
                self._tx_cache_key = None
            self._control_word = self._next_auto_controlword_locked(state)

        out_len = len(slave.output) if slave.output else None
        key = (
            self._target_position, self._target_velocity, self._target_torque,
            self._target_mode, self._control_word, self._target_debug_outputs,
            out_len,
        )
        if key != self._tx_cache_key:
            self._tx_cache = encode_tx_pdo(
                key[0], key[1], key[2], key[3], key[4], key[5], output_len=out_len,
            )
            self._tx_cache_key = key
        write_output(master, self.slave_index, self._tx_cache)

    def _next_auto_controlword_locked(self, state):
        """Compute the TX controlword for this PDO cycle (caller holds ``_lock``)."""
        if self._cia_recovery is not None:
            self._pp_setpoint_phase = None
            return self._advance_cia402_recovery_locked(state)

        if self._manual_controlword is not None:
            self._pp_setpoint_phase = None
            return self._manual_controlword

        # Protective fault: zero motion and hold shutdown. Do NOT hold Fault Reset
        # (0x0080) forever — that swallows the rising edge the reset button needs.
        # One-shot rising edge of bit 7, then stay at shutdown until the user resets
        # or clears hold via clear_controlword() / reset_motor_error().
        if state in ("fault", "fault_reaction"):
            self._target_velocity = 0
            self._target_torque = 0
            self._target_mode = Mode.STOP
            self._hold_after_fault = True
            self._pp_setpoint_phase = None
            if not self._fault_reset_edge_sent:
                # Ensure bit 7 was low first (manual/auto may already be 0x0080).
                if (self._control_word & 0x0080) != 0:
                    return CIA402_CW_SHUTDOWN
                self._fault_reset_edge_sent = True
                return CIA402_CW_FAULT_RESET
            return CIA402_CW_SHUTDOWN

        if self._hold_after_fault:
            self._target_velocity = 0
            self._target_torque = 0
            self._pp_setpoint_phase = None
            if state in ("switched_on", "operation_enabled", "ready_to_switch_on"):
                return CIA402_CW_SHUTDOWN
            return next_control_word(state)

        base = next_control_word(state)

        if self._target_mode == Mode.HOMING and state == "operation_enabled":
            req = self._homing_request
            if req == "arm":
                now = time.monotonic()
                if int(self._state.get("mode_display", 0) or 0) == Mode.HOMING:
                    if self._homing_t0 is None:
                        self._homing_t0 = now
                    elif now - self._homing_t0 >= HOMING_ARM_S:
                        self._homing_request = "run"
                else:
                    self._homing_t0 = None
            if self._homing_request == "run":
                return base | CIA402_CW_NEW_SETPOINT
            return base & ~CIA402_CW_NEW_SETPOINT

        # Profile Position: after debounce, pulse Control Word bit 4 so the drive latches 0x607A.
        # Closed-loop on SW bit 12 (set-point acknowledge) so the edge cannot be lost when
        # frames are delayed; the timeouts only guard against a drive that never answers.
        if self._target_mode == Mode.PROFILE_POSITION and state == "operation_enabled":
            now = time.monotonic()
            if (
                self._pp_setpoint_phase is None
                and self._pp_setpoint_due is not None
                and now >= self._pp_setpoint_due
            ):
                self._pp_setpoint_due = None
                self._pp_retries = 0
                self._pp_enter_phase_locked("low", now)

            phase = self._pp_setpoint_phase
            if phase is not None:
                status = int(self._state.get("status", 0) or 0)
                ack = (status & CIA402_SW_SETPOINT_ACK) != 0
                # Bit 12 only means "set-point acknowledge" while the drive runs pp.
                in_pp = int(self._state.get("mode_display", 0) or 0) == Mode.PROFILE_POSITION
                elapsed = now - self._pp_phase_t0

                rel = CIA402_CW_ABS_REL if self._pp_relative else 0
                if phase == "low":
                    # Bit 4 low until the drive reports ack = 0, so the next high is a real edge.
                    # Keep bit 6 stable through the whole handshake so the rising edge samples it.
                    if (in_pp and not ack and elapsed >= PP_SETPOINT_MIN_LOW_S) or \
                            elapsed >= PP_SETPOINT_LOW_TIMEOUT_S:
                        self._pp_enter_phase_locked("high", now)
                    return 0x000F | rel
                if phase == "high":
                    # Bit 4 high until the drive acknowledges the set-point.
                    if ack and elapsed >= PP_SETPOINT_MIN_LOW_S:
                        self._pp_enter_phase_locked("release", now)
                    elif elapsed >= PP_SETPOINT_ACK_TIMEOUT_S:
                        self._pp_retries += 1
                        if self._pp_retries < PP_SETPOINT_MAX_RETRIES:
                            self._pp_enter_phase_locked("low", now)
                        else:
                            self._pp_enter_phase_locked("release", now)
                    return 0x001F | rel
                if phase == "release":
                    # Bit 4 low until ack clears (or timeout), then the handshake is idle.
                    if (not ack) or elapsed >= PP_SETPOINT_LOW_TIMEOUT_S:
                        self._pp_setpoint_phase = None
                        self._pp_relative = False
                    return 0x000F | rel

        return base

    def _pp_enter_phase_locked(self, phase, now):
        self._pp_setpoint_phase = phase
        self._pp_phase_t0 = now

    def _ingest_ripple_lut_word_locked(self, packed14: float) -> None:
        decoded = decode_packed_lut_word(packed14)
        if decoded is None:
            return
        marker, idx, raw = decoded
        if marker == TORQUE_RIPPLE_LUT_MARKER:
            i = idx & (TORQUE_RIPPLE_LUT_N - 1)
            if self._torque_lut[i] is None:
                self._torque_lut_filled += 1
            self._torque_lut[i] = raw
        elif marker == TORQUE_RIPPLE_LUT_HEADER_MARKER:
            i = idx & 0x3
            byte = raw & 0xFF
            if i == 0:
                self._ripple_lut_version = byte
            elif i == 1:
                self._ripple_lut_crc_lo = byte
            elif i == 2:
                self._ripple_lut_crc = (self._ripple_lut_crc_lo & 0xFF) | (byte << 8)
            else:
                self._ripple_lut_valid = byte
        elif marker == HOST_COGGING_LUT_ACK_MARKER:
            self._host_cog_ack_base = int(idx)
            self._host_cog_written = int(raw)
        elif marker == HOST_ENCODER_LUT_ACK_MARKER:
            self._host_enc_ack_base = int(idx)
            self._host_enc_written = int(raw)

    @staticmethod
    def _lut_snapshot(n, lut, filled):
        return {
            "n": n,
            "filled": filled,
            "has_data": filled > 0,
            "lut": lut,
            "lut_mA": [None if v is None else round(v * 0.1, 2) for v in lut],
        }

    def torque_ripple_lut_snapshot(self) -> dict:
        """Copy of the cogging LUT accumulated at PDO rate."""
        with self._lock:
            torque = list(self._torque_lut)
            tfilled = self._torque_lut_filled
            version = self._ripple_lut_version
            crc = self._ripple_lut_crc
            valid = self._ripple_lut_valid
        out = self._lut_snapshot(TORQUE_RIPPLE_LUT_N, torque, tfilled)
        out["lut_version"] = version
        out["lut_version_expected"] = TORQUE_RIPPLE_LUT_VERSION
        out["lut_crc"] = crc
        out["lut_header_ok"] = version is not None and version > 0
        out["lut_version_ok"] = version == TORQUE_RIPPLE_LUT_VERSION
        out["lut_crc_ok"] = valid == 1
        out["valid"] = valid
        return out

    def get_capture_hz(self):
        """Measured motor PDO update rate (distinct incoming payloads / s).

        The master may poll faster than the drive produces new process data.
        Counting bitwise-new RX frames is the rate actually coming from the
        motor, not the configured cycle or the software wait loop.
        """
        now = time.perf_counter()
        n = self._motor_pdo_n
        dt = now - self._capture_t0
        if dt >= 0.2:
            self._capture_hz = (n - self._capture_n0) / dt if dt > 0 else 0.0
            self._capture_n0 = n
            self._capture_t0 = now
        return self._capture_hz

    def _recovery_timeout_ticks(self):
        """PDO-cycle counts scaled from wall time (``self.cycle_time``)."""
        c = max(float(self.cycle_time), 1e-6)

        def n_seconds(sec, floor_n):
            return max(floor_n, int(sec / c))

        return {
            "min_after_condition": max(2, int(0.001 / c)),
            "fault_reset_max": n_seconds(2.0, 100),
            "phase_max": n_seconds(1.5, 300),
        }

    def _advance_cia402_recovery_locked(self, state):
        """CiA 402 fault reset then shutdown / switch-on / enable (lock held).

        Always forces Control Word bit 7 low for a few cycles before asserting
        ``0x0080``, so a rising edge is guaranteed even if the previous CW
        already had Fault Reset high.
        """
        r = self._cia_recovery
        if r is None:
            return next_control_word(state)
        to = r["timeouts"]
        min_ac = to["min_after_condition"]
        faultish = ("fault", "fault_reaction")

        t = r["tick"] + 1
        r["tick"] = t
        phase = r["phase"]

        if phase == "fault_reset_low":
            # Drop bit 7 so the following 0x0080 is a rising edge.
            if t >= max(3, min_ac):
                r["phase"] = "fault_reset"
                r["tick"] = 0
            return CIA402_CW_SHUTDOWN

        if phase == "fault_reset":
            if state not in faultish and t >= min_ac:
                r["phase"] = "shutdown"
                r["tick"] = 0
                return CIA402_CW_SHUTDOWN
            if t >= to["fault_reset_max"]:
                r["phase"] = "shutdown"
                r["tick"] = 0
                return CIA402_CW_SHUTDOWN
            return CIA402_CW_FAULT_RESET

        if phase == "shutdown":
            if state == "ready_to_switch_on" and t >= min_ac:
                r["phase"] = "switch_on"
                r["tick"] = 0
                return CIA402_CW_SWITCH_ON
            if t >= to["phase_max"]:
                self._cia_recovery = None
                return next_control_word(state)
            return CIA402_CW_SHUTDOWN

        if phase == "switch_on":
            if state == "switched_on" and t >= min_ac:
                r["phase"] = "enable_op"
                r["tick"] = 0
                return CIA402_CW_ENABLE_OPERATION
            if t >= to["phase_max"]:
                self._cia_recovery = None
                return next_control_word(state)
            return CIA402_CW_SWITCH_ON

        if phase == "enable_op":
            if state == "operation_enabled" and t >= min_ac:
                self._cia_recovery = None
                return CIA402_CW_ENABLE_OPERATION
            if t >= to["phase_max"]:
                self._cia_recovery = None
                return next_control_word(state)
            return CIA402_CW_ENABLE_OPERATION

        self._cia_recovery = None
        return next_control_word(state)

    def on_reconnect(self, master):
        """Called by the bus after a successful reconnect."""
        with self._lock:
            self._target_mode = Mode.STOP
            self._target_position = 0
            self._target_velocity = 0
            self._target_torque = 0
            self._manual_controlword = 0x0006
            self._armed = self._enable_due = False
            self._cia_recovery = None
        print(f"[MOTOR {self.slave_index}] Reconnected — held in STOP")

    def safe_stop(self):
        """Zero setpoints; called by the bus before closing."""
        with self._lock:
            self._target_torque = 0
            self._target_velocity = 0
            self._target_mode = Mode.STOP

    # ------------------------------------------------------------------
    # Context manager
    # ------------------------------------------------------------------

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.disconnect()
        return False

    def __del__(self):
        try:
            if self._owns_bus and self._bus:
                self.disconnect()
            elif self.master:
                self.disconnect()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    @staticmethod
    def list_adapters():
        """Print and return available network adapters.

        Returns:
            list: Adapter objects from PySOEM.
        """
        adapters = pysoem.find_adapters()
        print("Available network adapters:")
        for i, adapter in enumerate(adapters):
            print(f"  {i}: {adapter.name} - {adapter.desc}")
        return adapters

    def connect(self):
        """Open the EtherCAT connection and bring the motor to OP state.

        In standalone mode, creates a private :class:`EtherCATBus` and
        opens it.  In shared-bus mode this is a no-op (call
        ``bus.open()`` instead).

        Raises:
            ConnectionError: If no adapters/slaves are found or the state
                transition fails.
            ConfigurationError: If PDO mapping fails.
        """
        if not self._owns_bus:
            return

        self._bus = self.create_bus()
        self._bus.auto_reconnect = self.auto_reconnect
        self._bus.register_slave(self)
        with self._lock:
            self._target_mode = Mode.STOP
            self._target_torque = 0
            self._target_velocity = 0
            self._manual_controlword = 0x0006
            self._control_word = 0x0006
            self._armed = self._auto_enable
            self._enable_due = self._position_set = False
            self._cia_recovery = None
            self._tx_cache_key = None
        self._bus.open()

        # Expose master for backward compat (SDO access, etc.)
        self.master = self._bus.master
        try:
            self._bus.wait_settled(timeout=0.8)
        except Exception:
            pass

    def create_bus(self):
        """Build an :class:`EtherCATBus` for this motor. Does not open it."""
        cycle_ms = self.cycle_time * 1000
        if self._realtime:
            bus_kw = dict(
                cycle_time_ms=cycle_ms,
                processdata_cycle_ms=cycle_ms,
                timing_stats=True,
                timing_policy="precise",
            )
        else:
            # GUI: sleep-wait (low_cpu), but allow ~4 kHz. 1 ms was too slow;
            # going below 0.25 ms mostly busy-yields and pegs a core.
            bus_ms = max(float(cycle_ms), 0.25)
            self.rx_timeout_us = int(bus_ms * 2000)
            bus_kw = dict(
                cycle_time_ms=bus_ms,
                processdata_cycle_ms=bus_ms,
                timing_stats=False,
                timing_policy="low_cpu",
                timer_resolution_us=250,
            )
            print(f"[HDrive] GUI bus {bus_ms:.2f} ms (~{1000.0 / bus_ms:.0f} Hz), "
                  f"timing_policy=low_cpu")
        bus_kw["reconnect_lock"] = MAILBOX_LOCK
        sig = inspect.signature(EtherCATBus.__init__)
        bus_kw = {k: v for k, v in bus_kw.items() if k in sig.parameters}
        return EtherCATBus(
            adapter=self.adapter,
            pdo_config_path=self._pdo_config_path,
            **bus_kw,
        )

    def disconnect(self):
        """Stop the motor and close the EtherCAT connection.

        In shared-bus mode, only unregisters this slave from the bus.
        """
        if self._owns_bus and self._bus:
            self._bus.close()
            self._bus = None
            self.master = None
            print("Disconnected")
        elif self._bus:
            self.safe_stop()
            self._bus.unregister_slave(self)
            self.master = None

    # ------------------------------------------------------------------
    # Motor control API
    # ------------------------------------------------------------------

    def clear_ripple_luts(self):
        """Drop accumulated cogging LUT samples (e.g. at calibration start)."""
        with self._lock:
            self._torque_lut = [None] * TORQUE_RIPPLE_LUT_N
            self._torque_lut_filled = 0
            self._ripple_lut_version = None
            self._ripple_lut_crc_lo = 0
            self._ripple_lut_crc = None
            self._ripple_lut_valid = None

    def set_mode(self, mode):
        """Set the operation mode.

        The first mode after the connect or after :meth:`stop` also switches the
        motor on. After :meth:`set_controlword`, a fault or a reconnect of the bus
        call :meth:`enable`. In a position mode without a target the motor stays
        where it is.

        Args:
            mode: One of :class:`Mode` constants (e.g. ``Mode.TORQUE``).
        """
        if mode in PASSWORD_MODES:
            self._send_password()  # before the mode goes out with the process data
        with self._lock:
            if mode != Mode.PROFILE_POSITION:
                self._pp_setpoint_phase = None
                self._pp_setpoint_due = None
                self._pp_retries = 0
            if mode != Mode.HOMING:
                self._homing_request = None
            self._target_mode = mode
            if self._armed:
                self._armed = mode == Mode.STOP
                self._enable_due = not self._armed
            elif mode == Mode.STOP:
                self._enable_due = False
            if mode == Mode.CALIBRATION_RIPPLE:
                self._torque_lut = [None] * TORQUE_RIPPLE_LUT_N
                self._torque_lut_filled = 0
                self._ripple_lut_version = None
                self._ripple_lut_crc_lo = 0
                self._ripple_lut_crc = None
                self._ripple_lut_valid = None

    def set_position(self, position, *, commit_setpoint=True, relative=False):
        """Set target position in degrees.

        In Profile Position mode (``Mode.PROFILE_POSITION`` / 0x6060 = 1) this also
        schedules a Control Word bit-4 pulse after a short debounce so slider drag
        does not restart the handshake every pixel. Cyclic Synchronous Position
        (mode 8) needs no pulse.

        Args:
            position: Target position in degrees (absolute), or delta when ``relative``.
            commit_setpoint: If False, only update the PDO target (no bit-4 pulse).
            relative: If True, treat ``position`` as a delta from the last known
                actual shaft angle and resolve to an absolute 0x607A value here.
                (GUI path — works with firmware that ignores CW bit 6. Fieldbus
                masters that write a raw delta should set CW bit 6 themselves.)
        """
        with self._lock:
            pos = float(position)
            if relative:
                actual = float(self._state.get("position", 0) or 0)
                pos = actual + pos
            self._target_position = int(round(pos * 10.0))
            self._position_set = True
            if commit_setpoint and self._target_mode == Mode.PROFILE_POSITION:
                # Debounce until the slider settles, then one low→high pulse.
                # Abort any in-flight pulse so bit 4 returns low while we wait —
                # otherwise continuous writes keep bit 4 high and swallow rising edges.
                # The "low" phase then waits for ack = 0 before the next edge.
                self._pp_setpoint_phase = None
                self._pp_retries = 0
                # PDO is absolute after host-side relative resolve — never set bit 6 here.
                self._pp_relative = False
                self._pp_setpoint_due = time.monotonic() + PP_SETPOINT_DEBOUNCE_S
                self._tx_cache_key = None
            else:
                self._pp_relative = False

    def hold_current_position(self):
        """Copy actual position into the position demand so CSP does not move.

        Returns:
            The held position in degrees.
        """
        pos = self.get_position()
        if pos is None:
            pos = 0.0
        pos = float(pos)
        # CSP / hold: do not trigger a Profile Position set-point pulse.
        self.set_position(pos, commit_setpoint=False)
        return pos

    def set_velocity(self, velocity):
        """Set target velocity in deg/s (CoE 0x60FF).

        Args:
            velocity: Target velocity (int, deg/s). 360 = 60 RPM.
        """
        with self._lock:
            self._target_velocity = int(velocity)

    def set_torque(self, torque):
        """Set target torque in milli-Newton-metres.

        Args:
            torque: Target torque (int, mNm).
        """
        with self._lock:
            self._target_torque = int(torque)

    def stop(self):
        """Stop the motor: mode ``STOP``, torque 0, CiA 402 shutdown.

        Holds controlword ``0x0006`` so the power stage leaves Operation
        enabled, until the next :meth:`set_mode` (with ``auto_enable=False``:
        until :meth:`enable`).

        Returns:
            bool: Always ``True``.
        """
        self.set_mode(Mode.STOP)
        self.set_torque(0)
        self.set_controlword(0x0006)
        with self._lock:
            self._armed = self._auto_enable
            self._position_set = False
        return True

    def start_homing(self):
        """Hard-stop homing: switch to mode 6, enable, then raise Control Word bit 4.

        Method and parameters come from 0x6098 / 0x6099 / 0x609A / 0x607C / 0x66D0
        (write them first). Progress: Status Word bits 10/12/13 and 0x66D0:9.
        """
        self.set_mode(Mode.HOMING)
        with self._lock:
            self._homing_request = "arm"
            self._homing_t0 = None
        self.clear_controlword()

    def stop_homing(self):
        """Drop Control Word bit 4: the drive interrupts homing and holds its position."""
        with self._lock:
            self._homing_request = None
            self._homing_t0 = None

    def enable(self):
        """Release the connect-time shutdown hold and let CiA 402 enable.

        Connect leaves the drive in STOP with controlword ``0x0006``. The first
        :meth:`set_mode` releases it too; with ``auto_enable=False`` only this
        call (or :meth:`clear_controlword`) does.
        """
        self.clear_controlword()

    def disable(self):
        """Disable the motor (zero torque and velocity setpoints)."""
        with self._lock:
            self._target_torque = 0
            self._target_velocity = 0

    def set_controlword(self, controlword):
        """Manually override the CiA 402 controlword.

        This bypasses the automatic state machine and cancels any in-flight
        CiA fault recovery from :meth:`reset_motor_error`.  Call
        :meth:`clear_controlword` to return to automatic control.

        Args:
            controlword: 16-bit controlword value.
        """
        with self._lock:
            cw = int(controlword) & 0xFFFF
            self._armed = self._enable_due = False
            self._manual_controlword = cw
            self._control_word = cw
            self._cia_recovery = None
            self._tx_cache_key = None

    def clear_controlword(self):
        """Clear the manual controlword override.

        The automatic CiA 402 state machine resumes.  Any in-progress
        :meth:`reset_motor_error` CiA recovery sequence is cancelled.
        """
        with self._lock:
            self._manual_controlword = None
            self._armed = self._enable_due = False
            self._cia_recovery = None
            self._hold_after_fault = False
            self._fault_reset_edge_sent = False
            self._tx_cache_key = None

    def get_controlword(self):
        """Return the current manual controlword, or ``None`` if automatic."""
        with self._lock:
            return self._manual_controlword

    # ------------------------------------------------------------------
    # Telemetry / status
    # ------------------------------------------------------------------

    def get_position(self):
        """Return the actual position in degrees."""
        with self._lock:
            return self._state.get("position", 0)

    def get_velocity(self):
        """Return the actual velocity in RPM."""
        with self._lock:
            return self._state.get("velocity", 0) / 6

    def get_torque(self):
        """Return the actual torque."""
        with self._lock:
            return self._state.get("torque", 0)

    def get_status(self):
        """Return a snapshot of all motor status fields as a dict."""
        with self._lock:
            return dict(self._state)

    def get_state_name(self):
        """Return the current CiA 402 state name (e.g. ``"operation_enabled"``)."""
        with self._lock:
            status = self._state.get("status", 0)
            return cia402_state_from_status(status)

    def get_debug_values(self):
        """Return 16 REAL32 debug values from PDO 0x1A05, or ``None``."""
        return self._state.get("debug_values", None)

    def get_comm_stats(self):
        """Return communication and cycle-timing statistics.

        In shared-bus mode the stats come from the bus.

        Returns:
            dict: Keys include ``ok_count``, ``error_count``,
            ``success_rate``, ``cycle_time_actual_ms``, etc.
        """
        bus = self._bus
        if bus and not self._owns_bus:
            ok = bus._comm_ok_count
            err = bus._comm_error_count
        else:
            ok = bus._comm_ok_count if bus else self._comm_ok_count
            err = bus._comm_error_count if bus else self._comm_error_count

        total = ok + err
        success_rate = (ok / total * 100) if total > 0 else 0.0

        cycle_avg = (
            (self._cycle_time_sum / ok) if ok > 0 else 0.0
        )
        jitter = (
            max(self._cycle_time_max - self.cycle_time, self.cycle_time - self._cycle_time_min)
            if ok > 0
            else 0.0
        )

        return {
            "ok_count": ok,
            "error_count": err,
            "total_count": total,
            "success_rate": success_rate,
            "last_wkc": self._last_wkc,
            "cycle_time_target_ms": self.cycle_time * 1000,
            "cycle_time_actual_ms": (
                self._last_cycle_time * 1000 if self._last_cycle_time else 0.0
            ),
            "cycle_time_min_ms": (
                self._cycle_time_min * 1000 if self._cycle_time_min != float("inf") else 0.0
            ),
            "cycle_time_max_ms": self._cycle_time_max * 1000,
            "cycle_time_avg_ms": cycle_avg * 1000,
            "cycle_time_jitter_ms": jitter * 1000,
            "capture_hz": self.get_capture_hz(),
        }

    # ------------------------------------------------------------------
    # SDO read / write
    # ------------------------------------------------------------------

    def _send_password(self):
        master = self._get_master()
        if master is None:
            return
        try:
            master.slaves[self.slave_index].sdo_write(PASSWORD_OBJ, 0, PASSWORD.ljust(8, b"\x00"))
        except Exception as exc:
            # Firmware without 0x66F8 locks nothing. Otherwise the drive stays in mode 0.
            print(f"[HDrive] password for the calibration not accepted: {exc}")

    def _get_master(self):
        """Return the active pysoem master, preferring the bus.

        With a bus this is a :class:`_GuardedMaster`: its slaves' SDO/FoE calls
        wait for a reconnect and refuse a master that has been replaced.
        """
        if self._bus is None:
            return self.master
        master = self._bus.master
        if master is None:
            return None
        view = self._guarded_master
        if view is None or view._master is not master:
            view = _GuardedMaster(self._bus, master)
            self._guarded_master = view
        return view

    def read_sdo(self, index, subindex, data_type=None):
        """Read an SDO object from the drive.

        Args:
            index: Object index (e.g. ``0x6660``).
            subindex: Object subindex.
            data_type: Optional :mod:`struct` format character
                (``'I'`` = UINT32, ``'H'`` = UINT16, ``'i'`` = INT32, …).
                When *None* (default) the size is auto-detected from the
                slave response and unpacked as an unsigned integer.

        Returns:
            The unpacked value, or ``None`` on error.
        """
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        try:
            slave = master.slaves[self.slave_index]
            if data_type is not None:
                size = struct.calcsize(f"<{data_type}")
                sizes = [size]
                if data_type in ("B", "b"):
                    sizes = [1, 2, 4, 0]
                last_exc = None
                for sz in sizes:
                    try:
                        data_bytes = (
                            slave.sdo_read(index, subindex)
                            if sz == 0
                            else slave.sdo_read(index, subindex, sz)
                        )
                    except Exception as exc:
                        last_exc = exc
                        continue
                    if not data_bytes:
                        continue
                    if data_type in ("B", "b"):
                        return data_bytes[0]
                    if len(data_bytes) >= size:
                        return struct.unpack(f"<{data_type}", data_bytes[:size])[0]
                if last_exc:
                    print(f"Error reading SDO 0x{index:04X}:0x{subindex:02X}: {last_exc}")
                return None
            try:
                data_bytes = slave.sdo_read(index, subindex)
            except Exception:
                data_bytes = None
            if not data_bytes:
                for size, fmt in ((1, "B"), (2, "H"), (4, "I")):
                    try:
                        data_bytes = slave.sdo_read(index, subindex, size)
                    except Exception:
                        continue
                    if data_bytes and len(data_bytes) >= size:
                        return struct.unpack(f"<{fmt}", data_bytes[:size])[0]
                return None
            n = len(data_bytes)
            if n >= 4:
                return struct.unpack("<I", data_bytes[:4])[0]
            if n >= 2:
                return struct.unpack("<H", data_bytes[:2])[0]
            return data_bytes[0]
        except Exception as exc:
            print(f"Error reading SDO 0x{index:04X}:0x{subindex:02X}: {exc}")
            return None

    def write_sdo(self, index, subindex, value, data_type=None):
        """Write a value to an SDO object.

        The data size is determined automatically: it first tries 4 bytes
        (UINT32), then 2 bytes (UINT16), then 1 byte (UINT8).  Pass
        *data_type* explicitly to force a specific packing format.

        Args:
            index: Object index.
            subindex: Object subindex.
            value: Integer value to write.
            data_type: Optional :mod:`struct` format character.
        """
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        val = int(value)
        if data_type is not None:
            slave.sdo_write(index, subindex, struct.pack(f"<{data_type}", val))
            return
        # 0x6620 damping factors are UINT8 (0…140). Other vendor/CiA objects
        # below are typically INT32; retry down to 16/8-bit if the slave rejects
        # the 4-byte write.
        if index == 0x6620 or index == 0x6638 or index == 0x60FE or index == 0x6695:
            formats = ("B", "b")
        elif index in (0x6630, 0x6631, 0x6632, 0x6633, 0x6634, 0x6635, 0x6636,
                       0x6629, 0x6640, 0x6645, 0x6660, 0x607F, 0x6083, 0x6084, 0x60A4):
            formats = ("i", "h", "b")
        else:
            formats = ("i", "h", "b") if val < 0 else ("I", "H", "B")
        for fmt in formats:
            try:
                slave.sdo_write(index, subindex, struct.pack(f"<{fmt}", val))
                return
            except Exception:
                continue
        raise CommunicationError(
            f"Failed to write SDO 0x{index:04X}:0x{subindex:02X}"
        )

    # ------------------------------------------------------------------
    # Error handling
    # ------------------------------------------------------------------

    def get_error_code(self):
        """Read the CiA 402 error code (0x603F).

        Returns:
            int: Error code (0 = no error), or ``None`` on failure.
        """
        master = self._get_master()
        if not master:
            return None
        try:
            slave = master.slaves[self.slave_index]
            raw = slave.sdo_read(0x603F, 0x00, 2)
            if raw and len(raw) >= 2:
                return struct.unpack("<H", raw)[0]
            return None
        except Exception as exc:
            print(f"Error reading error code: {exc}")
            return None

    def get_error_message(self, error_code=None):
        """Return a human-readable message for *error_code*.

        If *error_code* is ``None`` the current error code is read
        from the drive automatically.
        """
        if error_code is None:
            error_code = self.get_error_code()
        return error_message(error_code)

    def clear_error(self):
        """Clear the drive error by writing to 0x6637.

        This performs the HDrive manufacturer error clear (value ``100``).
        For a full recovery including CiA 402 fault handling, prefer
        :meth:`reset_motor_error`.

        Returns:
            bool: ``True`` on success.
        """
        master = self._get_master()
        if not master:
            return False
        try:
            slave = master.slaves[self.slave_index]
            slave.sdo_write(0x6637, 0x00, struct.pack("<b", 100))
            return True
        except Exception as exc:
            print(f"Error clearing error code: {exc}")
            return False

    def reset_motor_error(self):
        """Clear drive faults and run CiA 402 fault-reset + enable on PDO.

        Writes manufacturer error clear (``0x6637 = 100``), clears manual
        controlword override, then for several PDO cycles drives the firmware
        sequence from ``statemachine.h``: fault reset ``(cw & 0x0080) == 0x0080``,
        then shutdown ``0x0006``, switch on ``0x0007``, enable operation
        ``0x000F`` (CiA transitions 15 then standard enable path).

        Returns:
            bool: ``True`` if the SDO clear succeeded, ``False`` if not
            connected or the write failed.
        """
        ok = self.clear_error()
        with self._lock:
            self._manual_controlword = None
            self._hold_after_fault = False
            self._fault_reset_edge_sent = False
            self._target_velocity = 0
            self._target_torque = 0
            self._tx_cache_key = None
            # Start low so bit 7 rising edge is visible even if CW was 0x0080.
            self._cia_recovery = {
                "phase": "fault_reset_low",
                "tick": 0,
                "timeouts": self._recovery_timeout_ticks(),
            }
        return ok

    # ------------------------------------------------------------------
    # Debug outputs
    # ------------------------------------------------------------------

    def set_debug_outputs(self, values):
        """Set 8 INT32 debug output values (PDO 0x1605).

        ``values[0]`` is DEBUG0.  The web GUI uses firmware mode 4
        (``WEBUI_DEBUG_MODE``) — a frozen 16-float layout.  Do not reuse
        that mode for experiments; use 0–3 for live traces, 5 for the
        firmware current-step scope dump.

        Args:
            values: List/tuple of 8 integers, or ``None`` to disable.
        """
        if values is not None:
            if len(values) != 8:
                raise ValueError("values must be a list/tuple of 8 INT32 values")
            values = tuple(int(v) for v in values)
        with self._lock:
            self._target_debug_outputs = values

    def get_debug_outputs(self):
        """Current 8 INT32 RxPDO 0x1605 values (DEBUG0…DEBUG7), or zeros."""
        with self._lock:
            dbg = self._target_debug_outputs
            if not dbg:
                return list(WEBUI_DEBUG_OUTPUTS)
            return list(dbg)

    def patch_debug_outputs(self, updates):
        """Merge selected DEBUG0…DEBUG7 slots into the live RxPDO tuple.

        *updates* maps channel index 0…7 → int. DEBUG0 stays the TxPDO layout
        selector; the web GUI keeps it at mode 4.
        """
        with self._lock:
            cur = list(self._target_debug_outputs or WEBUI_DEBUG_OUTPUTS)
            if len(cur) != 8:
                cur = list(WEBUI_DEBUG_OUTPUTS)
            for key, val in (updates or {}).items():
                i = int(key)
                if 0 <= i < 8:
                    cur[i] = int(val)
            self._target_debug_outputs = tuple(cur)
            return list(cur)

    # ------------------------------------------------------------------
    # Control tuning helpers
    # ------------------------------------------------------------------

    def set_rotor_inertia(self, inertia):
        """Write rotor inertia (0x6633)."""
        self.write_sdo(0x6633, 0x00, inertia)

    def set_damping(self, damping):
        """Write damping coefficient (0x6634)."""
        self.write_sdo(0x6634, 0x00, damping)

    def set_control_bandwidth(self, torque_bw, velocity_bw=None, position_bw=None):
        """Write control-loop bandwidth parameters (0x6640).

        Args:
            torque_bw: Torque bandwidth (subindex 1, required).
            velocity_bw: Velocity bandwidth (subindex 2, optional).
            position_bw: Position bandwidth (subindex 3, optional).
        """
        self.write_sdo(0x6640, 0x01, int(torque_bw))
        if velocity_bw is not None:
            self.write_sdo(0x6640, 0x02, int(velocity_bw))
        if position_bw is not None:
            self.write_sdo(0x6640, 0x03, int(position_bw))

    def trigger_parameter_calculation(self):
        """Trigger firmware parameter recalculation (0x6637 = 1)."""
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        slave.sdo_write(0x6637, 0x00, struct.pack("<B", 1))

    def configure_control_parameters(
        self, rotor_inertia, damping, torque_bw, velocity_bw=None, position_bw=None
    ):
        """Set all control parameters and trigger recalculation.

        Args:
            rotor_inertia: Rotor inertia value.
            damping: Damping coefficient.
            torque_bw: Torque control bandwidth.
            velocity_bw: Velocity bandwidth (optional).
            position_bw: Position bandwidth (optional).
        """
        self.set_rotor_inertia(rotor_inertia)
        self.set_damping(damping)
        self.set_control_bandwidth(torque_bw, velocity_bw, position_bw)
        self.trigger_parameter_calculation()
        print("Control parameters configured and calculation triggered")

    @staticmethod
    def _ripple_snapshot_is_cleared(snap, min_zeros=32):
        """True when the PDO dump has delivered enough zero cogging samples."""
        lut = (snap or {}).get("lut") or []
        zeros = 0
        for v in lut:
            if v is None:
                continue
            if v != 0:
                return False
            zeros += 1
        return zeros >= min_zeros

    def erase_ripple_luts(self, timeout_s=2.0):
        """Zero cogging + velocity LUTs on the drive (0x6637 = 6) and drop the live buffer.

        Waits until the PDO dump carries zero cogging samples so a failed SDO
        cannot look like success.
        """
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        deadline = time.perf_counter() + float(timeout_s)
        last_exc = None
        while time.perf_counter() < deadline:
            try:
                slave.sdo_write(0x6637, 0x00, struct.pack("<B", 6))
                last_exc = None
            except Exception as exc:
                last_exc = exc
            self.clear_ripple_luts()
            time.sleep(0.3)
            if self._ripple_snapshot_is_cleared(self.torque_ripple_lut_snapshot()):
                self.clear_ripple_luts()
                return
        if last_exc is not None:
            raise CommunicationError(f"Drive did not clear ripple LUTs: {last_exc}")
        raise CommunicationError("Drive did not clear ripple LUTs (0x6637 = 6)")

    def apply_cogging_lut_ram(self, lut, hold_cycles=8, chunk_timeout_s=0.12):
        """Stream a 1024-bin cogging LUT into drive RAM (0x6637=13/14, DEBUG1–4).

        Waits for TxPDO ACK (marker 0x50) per chunk so bins are not skipped.
        Does not touch EEPROM. Sets ``rippleCurrentCalibrationValid`` on commit.
        *lut* values are int16 in the same units as the PDO dump (0.1 mA).
        """
        from hdrive_etc.protocol import TORQUE_RIPPLE_LUT_N, WEBUI_DEBUG_MODE

        if lut is None or len(lut) != TORQUE_RIPPLE_LUT_N:
            raise ValueError(f"lut must have {TORQUE_RIPPLE_LUT_N} samples")
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        vals = [0] * TORQUE_RIPPLE_LUT_N
        for i, v in enumerate(lut):
            if v is None:
                continue
            iv = int(round(float(v)))
            if iv > 32767:
                iv = 32767
            elif iv < -32768:
                iv = -32768
            vals[i] = iv

        prev = list(self.get_debug_outputs())
        cycle = float(getattr(self, "cycle_time", 0.0002) or 0.0002)
        chunk = 6
        committed = False

        def _pack2(lo, hi):
            u = (int(lo) & 0xFFFF) | ((int(hi) & 0xFFFF) << 16)
            return u - 0x100000000 if u >= 0x80000000 else u

        def _ack():
            with self._lock:
                return self._host_cog_ack_base, self._host_cog_written

        def _wait_written(min_written, timeout_s):
            deadline = time.perf_counter() + float(timeout_s)
            while time.perf_counter() < deadline:
                _ack_base, written = _ack()
                if written >= min_written:
                    return written
                time.sleep(max(cycle, 0.0002))
            return None

        try:
            with self._lock:
                self._host_cog_ack_base = -1
                self._host_cog_written = 0
            slave.sdo_write(0x6637, 0x00, struct.pack("<B", 13))
            time.sleep(max(0.005, cycle * 10))

            for base in range(0, TORQUE_RIPPLE_LUT_N, chunk):
                packed = []
                for s in range(3):
                    i0 = base + s * 2
                    lo = vals[i0] if i0 < TORQUE_RIPPLE_LUT_N else 0
                    hi = vals[i0 + 1] if (i0 + 1) < TORQUE_RIPPLE_LUT_N else 0
                    packed.append(_pack2(lo, hi))
                expect = min(base + chunk, TORQUE_RIPPLE_LUT_N)
                ok_written = None
                for _try in range(80):
                    self.patch_debug_outputs({
                        0: WEBUI_DEBUG_MODE,
                        1: base,
                        2: packed[0],
                        3: packed[1],
                        4: packed[2],
                    })
                    time.sleep(max(cycle * hold_cycles, 0.0015))
                    ok_written = _wait_written(expect, chunk_timeout_s)
                    if ok_written is not None:
                        break
                    # Stale ACK with matching base but short written → force re-ingest
                    # by briefly parking DEBUG1 on an unaligned sentinel.
                    ack_base, written = _ack()
                    if ack_base == base and written < expect:
                        self.patch_debug_outputs({1: base + 1})
                        time.sleep(max(cycle * 2, 0.0004))
                if ok_written is None:
                    raise CommunicationError(
                        f"Host cogging LUT ACK timeout at base={base} "
                        f"(ack={_ack()}, need written>={expect})"
                    )

            # Final fill check before commit.
            _, written = _ack()
            if written < TORQUE_RIPPLE_LUT_N:
                for base in range(0, TORQUE_RIPPLE_LUT_N, chunk):
                    packed = []
                    for s in range(3):
                        i0 = base + s * 2
                        lo = vals[i0] if i0 < TORQUE_RIPPLE_LUT_N else 0
                        hi = vals[i0 + 1] if (i0 + 1) < TORQUE_RIPPLE_LUT_N else 0
                        packed.append(_pack2(lo, hi))
                    self.patch_debug_outputs({
                        0: WEBUI_DEBUG_MODE,
                        1: base,
                        2: packed[0],
                        3: packed[1],
                        4: packed[2],
                    })
                    time.sleep(max(cycle * hold_cycles, 0.0008))
                    _wait_written(min(base + chunk, TORQUE_RIPPLE_LUT_N), chunk_timeout_s)
                _, written = _ack()
            if written < TORQUE_RIPPLE_LUT_N:
                raise CommunicationError(
                    f"Incomplete cogging LUT upload ({written}/{TORQUE_RIPPLE_LUT_N})"
                )

            slave.sdo_write(0x6637, 0x00, struct.pack("<B", 14))
            time.sleep(max(0.005, cycle * 10))
            committed = True
            deadline = time.perf_counter() + 0.5
            while time.perf_counter() < deadline:
                st = self.get_status() or {}
                dbg = st.get("debug_values")
                if dbg is not None and len(dbg) > 14:
                    decoded = decode_packed_lut_word(dbg[14])
                    if decoded is None or decoded[0] != HOST_COGGING_LUT_ACK_MARKER:
                        break
                time.sleep(0.01)
        finally:
            if not committed:
                try:
                    # Case 14 with incomplete bins aborts write mode (valid=0).
                    slave.sdo_write(0x6637, 0x00, struct.pack("<B", 14))
                except Exception:
                    pass
            restore = list(prev) if len(prev) == 8 else [WEBUI_DEBUG_MODE, 0, 0, 0, 0, 0, 0, 0]
            restore[0] = WEBUI_DEBUG_MODE
            # Keep DEBUG1 phase trim; clear upload scratch DEBUG2–4.
            restore[1] = int(prev[1]) if len(prev) > 1 else 0
            restore[2] = 0
            restore[3] = 0
            restore[4] = 0
            self.set_debug_outputs(restore)

        if not committed:
            raise CommunicationError("Cogging LUT upload did not commit")

        # Wait until FOC gate sees valid=1 (header idx 3), else force-activate.
        deadline = time.perf_counter() + 1.0
        while time.perf_counter() < deadline:
            with self._lock:
                if self._ripple_lut_valid == 1:
                    break
            time.sleep(0.02)
        with self._lock:
            is_valid = self._ripple_lut_valid == 1
        if not is_valid:
            slave.sdo_write(0x6637, 0x00, struct.pack("<B", 15))
            time.sleep(0.05)
            deadline = time.perf_counter() + 1.0
            while time.perf_counter() < deadline:
                with self._lock:
                    if self._ripple_lut_valid == 1:
                        is_valid = True
                        break
                time.sleep(0.02)
        if not is_valid:
            raise CommunicationError("Cogging LUT uploaded but valid flag stayed 0 (FOC FF off)")

        with self._lock:
            self._torque_lut = list(vals)
            self._torque_lut_filled = TORQUE_RIPPLE_LUT_N
            self._ripple_lut_valid = 1
        return {"ok": True, "n": TORQUE_RIPPLE_LUT_N, "written": written, "valid": 1}

    def apply_encoder_compact_lut_ram(self, lut, hold_cycles=6, chunk_timeout_s=0.1):
        """Stream compact 50×int8 encoder LUT into drive RAM (0x6637=17/18).

        Expands to 4096 on commit. Does not touch EEPROM.
        """
        from hdrive_etc.protocol import WEBUI_DEBUG_MODE

        n = ENCODER_COMPACT_LUT_N
        chunk = 12
        if lut is None or len(lut) != n:
            raise ValueError(f"lut must have {n} samples")
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        vals = [0] * n
        for i, v in enumerate(lut):
            iv = int(round(float(v)))
            if iv > 127:
                iv = 127
            elif iv < -128:
                iv = -128
            vals[i] = iv

        prev = list(self.get_debug_outputs())
        cycle = float(getattr(self, "cycle_time", 0.0002) or 0.0002)
        committed = False

        def _pack4(a, b, c, d):
            u = ((int(a) & 0xFF) | ((int(b) & 0xFF) << 8) |
                 ((int(c) & 0xFF) << 16) | ((int(d) & 0xFF) << 24))
            return u - 0x100000000 if u >= 0x80000000 else u

        def _ack():
            with self._lock:
                return self._host_enc_ack_base, self._host_enc_written

        def _wait_written(min_written, timeout_s):
            deadline = time.perf_counter() + float(timeout_s)
            while time.perf_counter() < deadline:
                _b, written = _ack()
                if written >= min_written:
                    return written
                time.sleep(max(cycle, 0.0002))
            return None

        try:
            with self._lock:
                self._host_enc_ack_base = -1
                self._host_enc_written = 0
            slave.sdo_write(0x6637, 0x00, struct.pack("<B", 17))
            time.sleep(max(0.005, cycle * 10))

            for base in range(0, n, chunk):
                packed = []
                for s in range(3):
                    i0 = base + s * 4
                    packed.append(_pack4(
                        vals[i0] if i0 < n else 0,
                        vals[i0 + 1] if i0 + 1 < n else 0,
                        vals[i0 + 2] if i0 + 2 < n else 0,
                        vals[i0 + 3] if i0 + 3 < n else 0,
                    ))
                expect = min(base + chunk, n)
                ok_written = None
                for _try in range(40):
                    self.patch_debug_outputs({
                        0: WEBUI_DEBUG_MODE,
                        1: base,
                        2: packed[0],
                        3: packed[1],
                        4: packed[2],
                    })
                    time.sleep(max(cycle * hold_cycles, 0.0012))
                    ok_written = _wait_written(expect, chunk_timeout_s)
                    if ok_written is not None:
                        break
                    ack_base, written = _ack()
                    if ack_base == base and written < expect:
                        self.patch_debug_outputs({1: base + 1})
                        time.sleep(max(cycle * 2, 0.0004))
                if ok_written is None:
                    raise CommunicationError(
                        f"Host encoder LUT ACK timeout at base={base} "
                        f"(ack={_ack()}, need written>={expect})"
                    )

            _, written = _ack()
            if written < n:
                raise CommunicationError(f"Incomplete encoder LUT upload ({written}/{n})")

            slave.sdo_write(0x6637, 0x00, struct.pack("<B", 18))
            time.sleep(max(0.008, cycle * 20))
            committed = True
        finally:
            if not committed:
                try:
                    slave.sdo_write(0x6637, 0x00, struct.pack("<B", 18))
                except Exception:
                    pass
            restore = list(prev) if len(prev) == 8 else [WEBUI_DEBUG_MODE, 0, 0, 0, 0, 0, 0, 0]
            restore[0] = WEBUI_DEBUG_MODE
            restore[1] = int(prev[1]) if len(prev) > 1 else 0
            restore[2] = 0
            restore[3] = 0
            restore[4] = 0
            self.set_debug_outputs(restore)

        if not committed:
            raise CommunicationError("Encoder LUT upload did not commit")
        return {"ok": True, "n": n, "written": written, "valid": 1}

    def activate_cogging_lut_ram(self):
        """Set rippleCurrentCalibrationValid=1 for the electrical LUT already in RAM."""
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        slave.sdo_write(0x6637, 0x00, struct.pack("<B", 15))
        deadline = time.perf_counter() + 1.0
        while time.perf_counter() < deadline:
            with self._lock:
                if self._ripple_lut_valid == 1:
                    return {"ok": True, "valid": 1}
            time.sleep(0.02)
        with self._lock:
            self._ripple_lut_valid = 1
        return {"ok": True, "valid": 1}

    def save_cogging_lut_eeprom(self):
        """Write the electrical cogging LUT currently in RAM to EEPROM (0x6637=16).

        Does not reboot. Call after :meth:`apply_cogging_lut_ram` (or a capture
        Save path that left a valid table in RAM).
        """
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        slave.sdo_write(0x6637, 0x00, struct.pack("<B", 16))
        # flashData runs in the drive main loop — give the page rotate time.
        time.sleep(0.35)
        with self._lock:
            self._ripple_lut_valid = 1
        return {"ok": True, "eeprom": True, "valid": 1}

    def apply_cogging_lut_eeprom(self, lut, **kwargs):
        """Stream cogging LUT to RAM, then persist it to EEPROM."""
        ram = self.apply_cogging_lut_ram(lut, **kwargs)
        eep = self.save_cogging_lut_eeprom()
        out = dict(ram)
        out["eeprom"] = bool(eep.get("ok"))
        return out

    def erase_encoder_lut(self, timeout_s=2.0):
        """Zero encoder LUT + FOC offset on the drive (0x6637 = 7).

        Waits until the mode-4 PDO dump reports calibrationValid = 0.
        """
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        deadline = time.perf_counter() + float(timeout_s)
        last_exc = None
        while time.perf_counter() < deadline:
            try:
                slave.sdo_write(0x6637, 0x00, struct.pack("<B", 7))
                last_exc = None
            except Exception as exc:
                last_exc = exc
            time.sleep(0.3)
            st = self.get_status() or {}
            dbg = st.get("debug_values")
            if dbg is not None and len(dbg) > 15:
                packed = struct.unpack("<I", struct.pack("<f", float(dbg[15])))[0]
                if (packed & (1 << 19)) and ((packed >> 16) & 1) == 0:
                    return
        if last_exc is not None:
            raise CommunicationError(f"Drive did not clear encoder LUT: {last_exc}")
        return

    def factory_reset(self):
        """Restore NEMA factory defaults, save EEPROM, and reset (0x6637 = 3)."""
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        slave.sdo_write(0x6637, 0x00, struct.pack("<B", 3))

    def restart(self):
        """Save EEPROM and reboot the drive (0x6637 = 2). Does not factory-reset."""
        master = self._get_master()
        if not master:
            raise CommunicationError("Not connected")
        slave = master.slaves[self.slave_index]
        slave.sdo_write(0x6637, 0x00, struct.pack("<B", 2))

    @staticmethod
    def update_firmware_foe(adapter, data, filename="firmware.efw",
                            slave_index=0, password=0):
        """Upload an ``.efw`` image via FoE in BOOT (firmware 2.1.x).

        The drive only accepts File-over-EtherCAT in Bootstrap. After the
        last FoE chunk the master must request INIT so the bootloader copies
        the staged image. The drive then resets (~1 minute).
        """
        if not adapter:
            raise CommunicationError("No adapter specified")
        if not data:
            raise CommunicationError("Firmware image is empty")
        if len(data) > 896 * 1024:
            raise CommunicationError(
                f"Firmware image too large ({len(data)} bytes, max 896 KiB)"
            )

        name = filename or "firmware.efw"
        if isinstance(name, (bytes, bytearray)):
            name = name.decode("ascii", errors="replace")

        master = pysoem.Master()
        master.open(adapter)
        try:
            n = master.config_init()
            if n <= 0:
                raise CommunicationError("No EtherCAT slaves found")
            if slave_index >= n:
                raise CommunicationError(
                    f"Slave index {slave_index} out of range ({n} slaves)"
                )
            slave = master.slaves[slave_index]

            slave.state = pysoem.INIT_STATE
            slave.write_state()
            if slave.state_check(pysoem.INIT_STATE, 5_000_000) != pysoem.INIT_STATE:
                raise CommunicationError("Drive did not enter INIT for FoE")

            # ESI BootStrap (XMC + STM32): RX 0x1000/0x80, TX 0x1080/0x80.
            # pysoem config_init often leaves mailbox SMs at 0 when no ESI is
            # loaded; BOOT then fails with MailboxError (1, 0, 'No error').
            if hasattr(slave, "amend_mbx"):
                slave.amend_mbx("out", 0x1000, 0x80)
                slave.amend_mbx("in", 0x1080, 0x80)

            slave.state = pysoem.BOOT_STATE
            slave.write_state()
            if slave.state_check(pysoem.BOOT_STATE, 5_000_000) != pysoem.BOOT_STATE:
                raise CommunicationError(
                    "Drive did not enter BOOT. FoE update requires Bootstrap."
                )

            slave.foe_write(name, int(password), bytes(data), timeout=180_000_000)

            slave.state = pysoem.INIT_STATE
            slave.write_state()
            try:
                slave.state_check(pysoem.INIT_STATE, 5_000_000)
            except Exception:
                pass
        finally:
            try:
                master.close()
            except Exception:
                pass
        return True
