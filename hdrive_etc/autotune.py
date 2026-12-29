"""Autotuning of the position and speed controller (0x6060 = -95).

The drive does all the work: it measures the inertia with the load mounted, looks for resonances, sets notch filters
and raises the bandwidth as long as the loop keeps enough margin. It stores the result itself. If it fails or is
stopped, the values from before are back. This module starts it, follows it in debug layout 32 and reads the values.

No package imports, so a simulated drive can stand in for HDriveETC (see tests/test_autotune.py).
"""

from __future__ import annotations

import math
import threading
import time

MODE_STOP = 0
MODE_AUTOTUNE = -95
LAYOUT = 32               # tx[15] = 321, firmware since 2026-12-29
MARK = 321.0
WEBUI_LAYOUT = 4
FAULT_BIT = 0x0008
TIMEOUT_S = 130.0         # the drive gives up after 120 s
START_S = 3.0             # until the drive reports that it runs

NONE, RUNNING, OK, ABORTED, BLOCKED, NO_INERTIA, OSCILLATES = range(7)
STATE_DONE = 9

RESULT_TEXT = {
    ABORTED: "Stopped before the end. The values from before are kept.",
    BLOCKED: "The shaft did not follow. Is it blocked, or is the load too large? The values from before are kept.",
    NO_INERTIA: "The inertia is not clear. Does the shaft turn freely? The values from before are kept.",
    OSCILLATES: "The axis oscillates even with the slowest controller. The values from before are kept.",
}
UNSUPPORTED = "This firmware has no autotuning. Update the firmware first."


class AutotuneError(RuntimeError):
    """The message is shown to the user."""


def _num(v, default=0.0):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    return f if math.isfinite(f) else default


def parse(dbg):
    """Report of the drive from one debug frame, None if the frame has another layout."""
    if not dbg or len(dbg) < 16 or abs(_num(dbg[15]) - MARK) > 0.5:
        return None
    d = [_num(v) for v in dbg[:15]]
    notches = [{"freq_hz": round(d[i]), "depth": round(d[i + 1] / 1000.0, 3)} for i in (10, 12)]
    return {
        "result": int(round(d[0])), "state": int(round(d[1])), "time_s": round(d[2], 1), "inertia_gcm2": round(d[3], 1),
        "bandwidth_hz": round(d[4]), "ms_fast": round(d[5], 2), "ms_main": round(d[6], 2), "trying_hz": round(d[7]),
        "limit": int(round(d[8])), "notches": notches[:max(0, min(2, int(round(d[9]))))], "osc_a": round(d[14], 2),
    }


def read_report(motor, timeout=0.6):
    """Result of the last autotuning since the drive was started, None on firmware without it."""
    prev = list(motor.get_debug_outputs() or [WEBUI_LAYOUT])
    try:
        motor.patch_debug_outputs({0: LAYOUT})
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            r = parse((motor.get_status() or {}).get("debug_values"))
            if r is not None:
                return r
            time.sleep(0.01)
        return None
    finally:
        motor.patch_debug_outputs({0: int(prev[0])})


def read_values(motor):
    """Controller values in the drive. A value that cannot be read is None."""
    return {
        "inertia": motor.read_sdo(0x6633, 0, data_type="i"),
        "current_hz": motor.read_sdo(0x6640, 1, data_type="i"),
        "speed_hz": motor.read_sdo(0x6640, 2, data_type="i"),
        "position_hz": motor.read_sdo(0x6640, 3, data_type="i"),
        "filters": [motor.read_sdo(0x6647, i, data_type="H") for i in range(1, 9)],
        "feedforward": motor.read_sdo(0x6646, 0, data_type="B"),
    }


class AutotuneJob:
    """One run in the background, followed with snapshot()."""

    POLL_S = 0.01

    def __init__(self, drive, lock=None):
        self.drive = drive
        self.lock = lock or threading.Lock()
        self._abort = threading.Event()
        self._guard = threading.Lock()
        self._thread = None
        self._status = {"running": False, "error": None, "report": None, "before": None, "after": None}

    @property
    def running(self):
        return bool(self._thread and self._thread.is_alive())

    def snapshot(self):
        with self._guard:
            return dict(self._status, running=self.running)

    def _set(self, **kw):
        with self._guard:
            self._status.update(kw)

    def abort(self):
        self._abort.set()

    def start(self):
        if not self.lock.acquire(blocking=False):
            raise AutotuneError("Another test is running.")
        self._thread = threading.Thread(target=self._run, name="autotune", daemon=True)
        self._thread.start()

    def _run(self):
        prev = WEBUI_LAYOUT
        try:
            prev = int(list(self.drive.get_debug_outputs() or [WEBUI_LAYOUT])[0])
            if read_report(self.drive) is None:
                raise AutotuneError(UNSUPPORTED)
            self._set(before=read_values(self.drive))
            report = self._follow()
            self._set(report=report)
            if report["result"] != OK:
                raise AutotuneError(RESULT_TEXT.get(report["result"], f"Result {report['result']}."))
            time.sleep(0.6)  # the drive writes its EEPROM
            self._set(after=read_values(self.drive))
        except AutotuneError as exc:
            self._set(error=str(exc))
        except Exception as exc:
            self._set(error=f"Autotuning failed: {exc}")
        finally:
            try:
                self.drive.patch_debug_outputs({0: prev if prev != LAYOUT else WEBUI_LAYOUT})
            except Exception:
                pass
            self.lock.release()

    def _follow(self):
        """Start the mode and wait for its end. The motor is off afterwards, whatever happens."""
        d = self.drive
        try:
            d.set_mode(MODE_STOP)  # a mode that is still selected would not start again
            time.sleep(0.15)
            if self._abort.is_set():
                raise AutotuneError(RESULT_TEXT[ABORTED])
            d.patch_debug_outputs({0: LAYOUT})
            d.set_mode(MODE_AUTOTUNE)
            d.clear_controlword()
            seen, t0 = False, time.monotonic()
            while True:
                t = time.monotonic() - t0
                st = d.get_status() or {}
                r = parse(st.get("debug_values"))
                if r is not None and r["result"] == RUNNING:
                    seen = True
                    self._set(report=r)
                elif seen and r is not None and r["state"] == STATE_DONE:
                    if int(_num(st.get("status"))) & FAULT_BIT and r["result"] != OK:
                        raise AutotuneError("The drive reports a fault. The values from before are kept.")
                    return r
                if self._abort.is_set():
                    break
                if not seen and t > START_S:
                    raise AutotuneError("The drive did not start. Is there a fault, or is the supply off?")
                if t > TIMEOUT_S:
                    raise AutotuneError("The drive did not finish in time.")
                time.sleep(self.POLL_S)
        finally:
            d.stop()
            d.set_controlword(0x0006)
        # Stopped here: wait until the drive has put the values from before back.
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            r = parse((d.get_status() or {}).get("debug_values"))
            if r is not None and r["state"] == STATE_DONE and r["result"] > RUNNING:
                return r
            time.sleep(self.POLL_S)
        raise AutotuneError(RESULT_TEXT[ABORTED])
