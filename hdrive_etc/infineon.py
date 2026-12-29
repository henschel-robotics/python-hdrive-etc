"""What is different on the Infineon drives (HDrive17-ETC / HDrive23-ETC) in the web GUI.

The STM32 drives (HDrive17/23-ETC2) use the same product codes, so the two are
told apart by the device name 0x1008. Functions that only the ETC2 firmware has
are refused here and hidden in the GUI.
"""

import threading
import time

from .motor import Mode

STM32 = "stm32"
INFINEON = "infineon"

# 0x6637 values the Infineon firmware knows and the GUI may send:
# recalculate, save + restart, factory defaults + restart, zero position, clear error.
SPECIAL_COMMANDS = (1, 2, 3, 4, 100)
CALIBRATION_MODE = -99
CALIBRATION_TIMEOUT_S = 600.0

# GUI values that switch a mode on (see MotorBridge._handle_mode_switch): torque, position with and
# without path planner, speed with and without, stepper, limit-switch homing.
MODE_SWITCHES = (0, 8, 15, 16, 17, 18, 128, 129, 130, 133, 134, 135)

# Raw CoE ranges. Outside of them the firmware clamps, reports error 54 or computes useless gains.
LIMITS = {
    (0x6072, 0): (1, 3000), (0x607F, 0): (1, 24000), (0x6083, 0): (1, 1000000), (0x6084, 0): (1, 1000000),
    (0x6630, 0): (1, 65536), (0x6631, 0): (1, 65536), (0x6632, 0): (1, 65536), (0x6633, 0): (1, 65536),
    (0x6634, 0): (0, 65536), (0x6635, 0): (0, 65536),
    (0x6640, 1): (1, 5000), (0x6640, 2): (0, 500), (0x6640, 3): (0, 200),
    (0x6620, 1): (0, 140), (0x6620, 2): (0, 140), (0x6620, 3): (0, 140),
}

_BLOCKED = (
    "/api/drive-name", "/api/homing", "/api/lab_knob", "/api/autotune", "/api/param-integrity",
    "/api/ripple_settings", "/api/ripple_report", "/api/encoder_report", "/api/calibration_lut",
    "/api/torque_ripple_lut", "/api/erase_torque_ripple_lut",
    "/api/erase_encoder_lut", "/api/apply_encoder_lut", "/api/encoder_lut_harmonics",
    "/api/current_scope_dump", "/api/debug_mode", "/api/debug_outputs",
)


def generation(device_name, has_object) -> str:
    """``infineon`` or ``stm32``. *has_object(index, sub)* answers one SDO read.

    Early STM32 firmware also said "HDrive17-ETC", so a name without the 2 is
    checked against objects only the STM32 has. An unreadable name stays ``stm32``.
    """
    name = str(device_name or "").strip().upper()
    if not name.startswith("HDRIVE") or "ETC2" in name or "ETC" not in name:
        return STM32
    if has_object(0x66F1, 1) or has_object(0x6638, 0):
        return STM32
    return INFINEON


def image_generation(data):
    """Drive generation of a firmware file (.efw), None when it is not recognised."""
    if data[:4] == b"HENC":  # encrypted container
        return STM32
    if len(data) < 8:
        return None
    # Plain image: address of the reset routine in the flash of the processor.
    flash = int.from_bytes(data[4:8], "little") >> 16
    return INFINEON if flash == 0x0802 else STM32 if flash == 0x0800 else None


def blocked(path, more=()) -> bool:
    """True for GUI actions the Infineon firmware does not support."""
    return any(path == p or path.startswith(p + "/") for p in (*_BLOCKED, *more))


def check_write(index, value, sub=0) -> None:
    """Refuse values out of range and special commands that mean something else on this firmware (182 = serial number)."""
    low, high = LIMITS.get((int(index), int(sub)), (None, None))
    if low is not None and not low <= int(value) <= high:
        raise ValueError(f"0x{int(index):04X}:{int(sub):02X} = {int(value)} is out of range ({low} to {high})")
    if int(index) == 0x6637 and int(value) not in (0, *SPECIAL_COMMANDS):
        raise ValueError(f"0x6637 = {int(value)} is not available on the Infineon drive")


class Calibration:
    """Runs mode -99. The firmware ends it with a CPU reset, which drops the EtherCAT link.

    The mode must be back at STOP before the link returns: the bus sends the last
    outputs while it brings the drive up again, and -99 would start over.
    """

    LOST_S = 0.2       # no new input data for this long = the drive has restarted
    START_S = 5.0

    def __init__(self, motor, link_ok, poll_s=0.02):
        self._motor = motor
        self._link_ok = link_ok
        self._poll_s = poll_s
        self._t0 = time.monotonic()
        self._t_end = None
        self.state = "running"
        self.incomplete = False  # stopped half-way: the drive holds cleared calibration values in RAM
        self.note = "Calibration is running, the shaft turns."
        self._thread = threading.Thread(target=self._run, name="infineon-calibration", daemon=True)

    def start(self):
        self._thread.start()
        return self

    @property
    def running(self) -> bool:
        return self.state == "running"

    def join(self, timeout=None):
        self._thread.join(timeout)

    def status(self) -> dict:
        end = self._t_end if self._t_end is not None else time.monotonic()
        return {"ok": True, "state": self.state, "seconds": round(end - self._t0, 1), "note": self.note}

    def _finish(self, state, note):
        self._hold()
        self._t_end = time.monotonic()
        self.note = note
        self.state = state

    def _hold(self):
        self._motor.stop()
        self._motor.set_controlword(0x0006)

    def _run(self):
        try:
            self._watch()
        except Exception as exc:
            self._finish("error", f"Calibration watch failed: {exc}")

    def _watch(self):
        motor = self._motor
        motor.set_mode(Mode.STOP)
        time.sleep(0.15)
        motor.set_mode(CALIBRATION_MODE)
        motor.clear_controlword()
        seen = False
        last_count, last_new = motor._motor_pdo_n, time.monotonic()
        while True:
            time.sleep(self._poll_s)
            now = time.monotonic()
            if motor._motor_pdo_n != last_count:
                last_count, last_new = motor._motor_pdo_n, now
            if not self._link_ok() and now - last_new > self.LOST_S:
                if seen:
                    self._finish("done", "Calibration finished and stored. The drive restarts and reconnects by itself.")
                else:
                    self._finish("error", "Connection lost before the calibration started.")
                return
            mode = int(motor.get_status().get("mode_display") or 0)
            if mode > 127:
                mode -= 256
            if mode == CALIBRATION_MODE:
                seen = True
            elif seen:
                self.incomplete = True
                self._finish("error", "Calibration stopped before the end. Do not save now: switch the drive off and on, "
                                      "then the stored values are active again.")
                return
            elif now - self._t0 > self.START_S:
                self._finish("error", "The drive did not start the calibration. Clear the error and try again.")
                return
            if now - self._t0 > CALIBRATION_TIMEOUT_S:
                self.incomplete = True
                self._finish("error", "Calibration timed out, motor stopped. Do not save now: switch the drive off and on.")
                return
