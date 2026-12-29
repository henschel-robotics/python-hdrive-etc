"""Autotuning −95 against a simulated drive (no hardware needed)."""

import threading
import time

import pytest

from hdrive_etc import autotune as at


class Drive:
    """Layout 32 and the mode as in the firmware, 100 times faster."""

    def __init__(self, end=at.OK, supported=True, starts=True):
        self.end, self.supported, self.starts = end, supported, starts
        self.out, self.mode, self.t0, self.result, self.fault = [4, 0, 0, 0, 100, 50, 0, 0], 0, None, at.OK, 0
        self.stops, self.sdo = 0, {(0x6633, 0): 96, (0x6640, 1): 1000, (0x6640, 2): 90, (0x6640, 3): 50, (0x6646, 0): 1}

    def get_debug_outputs(self):
        return tuple(self.out)

    def patch_debug_outputs(self, patch):
        for k, v in patch.items():
            self.out[k] = v

    def set_mode(self, mode):
        if mode == at.MODE_AUTOTUNE and self.starts:
            self.t0, self.result = time.monotonic(), at.RUNNING
        elif mode == 0 and self.result == at.RUNNING:
            self.result = at.ABORTED
        self.mode = mode

    def clear_controlword(self):
        pass

    def set_controlword(self, value):
        pass

    def stop(self):
        self.stops += 1
        self.set_mode(0)

    def get_status(self):
        if self.result == at.RUNNING and time.monotonic() - self.t0 > 0.25:
            self.result = self.end
            if self.end == at.OK:
                self.sdo[(0x6640, 3)] = 35
        state = 5 if self.result == at.RUNNING else 9
        d = [self.result, state, 18.2, 96.4, 35, 1.52, 1.88, 36, 1, 1, 521, 200, 0, 0, 0.31, 321]
        if self.out[0] != 32 or not self.supported:
            d = [0.0] * 15 + [545.0]
        return {"debug_values": d, "status": self.fault}

    def read_sdo(self, index, sub, data_type=None):
        if data_type != {0x6647: "H", 0x6646: "B"}.get(index, "i"):
            return None  # length error, the drive takes only the size of the object
        return self.sdo.get((index, sub), 0)


def run(drive, during=None):
    lock = threading.Lock()
    job = at.AutotuneJob(drive, lock=lock)
    job.start()
    if during:
        time.sleep(0.25)
        during(job)
    job._thread.join(10)
    assert not job.running and not lock.locked() and drive.mode == 0 and drive.out[0] == 4
    return job.snapshot()


def test_passed():
    d = Drive()  # has the result of an earlier run, that must not end this one
    s = run(d)
    assert s["error"] is None and s["report"]["result"] == at.OK and d.stops == 1
    assert s["before"]["position_hz"] == 50 and s["after"]["position_hz"] == 35
    assert s["report"]["notches"] == [{"freq_hz": 521, "depth": 0.2}] and s["report"]["ms_main"] == 1.88


@pytest.mark.parametrize("end", [at.ABORTED, at.BLOCKED, at.NO_INERTIA, at.OSCILLATES])
def test_failed_in_the_drive(end):
    s = run(Drive(end))
    assert s["error"] == at.RESULT_TEXT[end] and s["after"] is None


def test_stop_button():
    d = Drive()
    s = run(d, lambda job: job.abort())
    assert s["error"] == at.RESULT_TEXT[at.ABORTED] and d.stops == 1 and s["after"] is None


def test_other_firmware_is_not_started():
    d = Drive(supported=False)
    s = run(d)
    assert s["error"] == at.UNSUPPORTED and d.stops == 0 and d.t0 is None


def test_drive_does_not_start(monkeypatch):
    monkeypatch.setattr(at, "START_S", 0.2)
    d = Drive(starts=False)
    assert "did not start" in run(d)["error"] and d.stops == 1


def test_fault_and_busy():
    d = Drive(at.ABORTED)
    d.fault = at.FAULT_BIT
    assert "fault" in run(d)["error"]
    lock = threading.Lock()
    lock.acquire()
    with pytest.raises(at.AutotuneError):
        at.AutotuneJob(Drive(), lock=lock).start()


def test_report_restores_the_layout():
    d = Drive()
    assert at.read_report(d)["bandwidth_hz"] == 35 and d.out[0] == 4
    assert at.read_report(Drive(supported=False), timeout=0.05) is None
