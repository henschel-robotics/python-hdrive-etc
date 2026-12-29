"""
Full-rate PDO scope buffer for the web GUI live plot and CSV export.
=====================================================================

The web GUI telemetry stream (``/api/telemetry-stream``) sends one snapshot
every 33 ms.  The drive delivers far more:

* **10 kHz scope burst** (TxPDO 0x1A07, firmware ``Common/ScopeBurst.h``):
  position, speed, Iq, Id and Iq_ref of every 2nd PWM ISR, packed up to 16
  per frame (10 per frame at a 1 ms bus cycle).  Each frame carries the
  firmware number of its first sample, so sample times are exact and gaps
  are detected.
* **PDO-rate dataset** (debug mode 4 in 0x1A05): phase currents, torque,
  supply voltages, demands, status: one value per bus cycle.

:class:`ScopeRing` keeps every sample as a fixed-size record (``RECORD``,
80 bytes) in a flat ring.  With a burst, each frame yields one record per
burst sample; the PDO-rate fields go into the newest of them and are NaN in
the others (no interpolated values).  Without 0x1A07 (older firmware) there
is one record per PDO frame and Iq/Id/Iq_ref are NaN.

The motor's PDO thread calls :meth:`ScopeRing.push_rx`; the web server
streams batches (``/api/scope-stream``) and exports CSV (``/api/scope.csv``).

Time base
---------
Sample times come from the drive clock (burst sample number × period, or
the µs stamp in mode-4 slot [0]) mapped onto the host clock by
:class:`_FwClock`, which follows the host clock slowly: no steps from host
scheduling jitter, no accumulated drift.  Without a usable drive clock
(older firmware with a 1 ms tick shared by several samples) the host
receive time is used.

Record layout (little endian, 80 bytes)
---------------------------------------
``d``  t_s           host-clock seconds (``time.perf_counter`` origin)
``d``  position      deg (float64 keeps 0.001 deg at 10^5 deg)
``f``  speed         deg/s
``f``  ia            A (phase A, sign as in the GUI: firmware sends -Ia)
``f``  ib            A
``f``  torque        mNm (actual)
``f``  vp            V  (power supply)
``f``  vs            V  (logic supply)
``f``  speed_demand  deg/s (0x606B)
``f``  pos_demand    deg   (0x6062 / 10)
``f``  torque_target 0x6071
``f``  statusword    0x6041
``f``  error         0x603F
``f``  temperature   PCB degC
``f``  din           bit0 IN1, bit1 IN2
``f``  iq            A (measured, burst only)
``f``  id            A (measured, burst only)
``f``  iq_ref        A (current-loop setpoint, burst only)

Slots without a value are NaN.
"""

from __future__ import annotations

import math
import struct
import threading
import time

RECORD = struct.Struct("<dd16f")
RECORD_SIZE = RECORD.size  # 80
_T_ONLY = struct.Struct("<d")

CHANNELS = (
    # key, CSV header, unit
    ("position", "position_deg", "deg"),
    ("speed", "speed_deg_s", "deg/s"),
    ("ia", "ia_A", "A"),
    ("ib", "ib_A", "A"),
    ("torque", "torque_mNm", "mNm"),
    ("vp", "vp_V", "V"),
    ("vs", "vs_V", "V"),
    ("speed_demand", "speed_demand_deg_s", "deg/s"),
    ("pos_demand", "pos_demand_deg", "deg"),
    ("torque_target", "torque_target", ""),
    ("statusword", "statusword", ""),
    ("error", "error_603F", ""),
    ("temperature", "temperature_C", "degC"),
    ("din", "din", ""),
    ("iq", "iq_A", "A"),
    ("id", "id_A", "A"),
    ("iq_ref", "iq_ref_A", "A"),
)

# Batch header for /api/scope-stream:
#   magic, first sample number, record count, lost samples (total),
#   sample rate Hz, record size, flags
STREAM_HEADER = struct.Struct("<4sIIIfHH")
STREAM_MAGIC = b"HSC2"

FLAG_FW_TIME = 0x1   # sample times from the drive clock
FLAG_BURST = 0x2     # 10 kHz burst (TxPDO 0x1A07) active

# Firmware mode-4 timestamp wraps like the XMC 32-bit 120 MHz counter.
_FW_WRAP_US = float(2 ** 32) / 120.0
_DUP_HOLDOFF = 256   # samples on host time after a duplicate firmware stamp
_PAUSE_S = 1.0       # drive-clock gap treated as a bus pause, not as loss
_POS_WRAP_DEG = float(2 ** 32) / 1000.0   # burst position: int32 milli-degree
_NO_MA = -32768      # burst current slot without a value

_NAN = float("nan")
_NAN_SLOW = (_NAN,) * 12
_F32 = struct.Struct("<f")
_U32 = struct.Struct("<I")


def _bits(v):
    """Raw uint32 bits of a REAL32 value (packed slots in debug mode 4)."""
    return _U32.unpack(_F32.pack(v))[0]


def _looks_like_u16(v):
    return math.isfinite(v) and v == int(v) and 0.0 <= v <= 65535.0


def _amps(ma):
    return _NAN if ma == _NO_MA else ma * 0.001


class _FwClock:
    """Map drive-clock seconds onto the host clock.

    The offset follows the host clock with a small gain per update, so host
    receive jitter (ms) moves sample times by µs only, and crystal drift
    between drive and host (tens of ppm) never accumulates.  A mismatch
    above ``jump_s`` (drive reset, stalled master) re-anchors at once.
    """

    def __init__(self, gain=0.0005, jump_s=0.05):
        self.gain = gain
        self.jump_s = jump_s
        self.off = None

    def reset(self):
        self.off = None

    def update(self, fw_s, t_host):
        if self.off is None:
            self.off = t_host - fw_s
            return self.off
        err = t_host - (fw_s + self.off)
        if abs(err) > self.jump_s:
            self.off = t_host - fw_s
        else:
            self.off += self.gain * err
        return self.off


class ScopeRing:
    """Thread-safe ring of fixed-size scope records (one per sample)."""

    def __init__(self, capacity: int = 1 << 19):
        self.capacity = int(capacity)
        self._buf = None           # bytearray, allocated on the first sample
        self._lock = threading.Lock()
        self._n = 0                # number of the newest record (1-based)
        self._base = 1             # number of the oldest valid record
        self.lost = 0              # samples missing according to the drive clock
        self.origin = time.perf_counter()
        self.burst = False
        self.raw_position = True   # False: position from 0x6064 (Infineon, its debug position is without the zero offset)
        self._fw_time = False
        self._clock = _FwClock()
        # mode-4 stamp state
        self._fw_prev = None
        self._fw_unwrapped = 0.0
        self._dup_hold = 0         # first duplicate stamp (old firmware) arms the hold-off
        self._period_us = 0.0
        # burst state
        self._seq_next = None      # unwrapped number of the next expected burst sample
        self._seq_hi = 0
        self._seq_last32 = None
        # rate estimate
        self._rate_hz = 0.0
        self._rate_t0 = self.origin
        self._rate_n0 = 0

    # ------------------------------------------------------------------
    # producer side (PDO thread)
    # ------------------------------------------------------------------

    def _slow_fields(self, rx, debug_mode):
        """PDO-rate fields ``(ia … din)``, mode-4 stamp, position, speed."""
        dbg = rx.get("debug_values")
        status = float(rx.get("status", 0))
        din = float((int(rx.get("din1") or 0) & 1) | ((int(rx.get("din2") or 0) & 1) << 1))
        webui = (
            dbg is not None and len(dbg) >= 16 and debug_mode in (4, 7)
            and not (abs(float(dbg[15]) + 7.0) < 0.5)  # mode-7 calibration snapshot
        )
        if not webui:
            fields = (_NAN, _NAN, float(rx.get("torque", _NAN)), _NAN, _NAN,
                      _NAN, _NAN, _NAN, status, _NAN, _NAN, din)
            return fields, None, float(rx.get("position", _NAN)), float(rx.get("velocity", _NAN))
        v10, v7 = float(dbg[10]), float(dbg[7])
        if 1.0 <= v10 <= 80.0:      # legacy firmware: plain Vp float
            vp, vs = v10, _NAN
        else:
            u = _bits(v10)
            vp, vs = ((u >> 16) & 0xFFFF) * 0.001, (u & 0xFFFF) * 0.001
        if _looks_like_u16(v7) and _looks_like_u16(float(dbg[15])):
            err = v7
        else:
            err = float(_bits(v7) & 0xFFFF)
        fields = (dbg[3], dbg[4], dbg[6], vp, vs, dbg[11], dbg[12] * 0.1, dbg[13],
                  status, err, dbg[8], din)
        position = dbg[1] if self.raw_position else rx.get("position", dbg[1])
        return fields, float(dbg[0]), float(position), float(dbg[2])

    def push_rx(self, t_host: float, rx: dict, debug_mode) -> None:
        """Append the samples of one decoded RX PDO (``decode_rx_pdo`` result)."""
        slow, stamp, pos, spd = self._slow_fields(rx, debug_mode)
        burst = rx.get("burst")
        if burst is not None:
            ref = rx.get("position")
            self._push_burst(t_host, burst, slow, pos if ref is None else float(ref))
            return
        if self.burst:              # burst disappeared (remap): fresh time base
            self.burst = False
            self._seq_next = None
            self._clock.reset()
        if stamp is not None:
            t = self._time_from_stamp(t_host, stamp)
        else:
            self._fw_prev = None
            self._fw_time = False
            t = t_host
        with self._lock:
            self._write(t - self.origin, pos, spd, slow, _NAN, _NAN, _NAN)

    def _write(self, t, pos, spd, slow, iq, idd, iqr):
        """Pack one record at the head (caller holds the lock)."""
        buf = self._buf
        if buf is None:
            buf = self._buf = bytearray(self.capacity * RECORD_SIZE)
        RECORD.pack_into(buf, (self._n % self.capacity) * RECORD_SIZE,
                         t, pos, spd, *slow, iq, idd, iqr)
        self._n += 1

    def _unwrap_seq(self, seq32):
        last = self._seq_last32
        if last is not None and seq32 < last and (last - seq32) > 0x80000000:
            self._seq_hi += 1
        self._seq_last32 = seq32
        return (self._seq_hi << 32) | seq32

    def _push_burst(self, t_host, burst, slow, ref_pos):
        seq32, period, samples = burst
        n = len(samples)
        if not self.burst:
            self.burst = True
            self._fw_prev = None
            self._seq_next = None
            self._clock.reset()
        if n == 0:
            return
        seq = self._unwrap_seq(seq32)
        skip = 0
        nxt = self._seq_next
        if nxt is not None:
            gap = seq - nxt
            if gap < 0:
                if -gap > 0x10000:          # sample number went back: drive reset
                    self._clock.reset()
                else:                       # overlap with the previous frame
                    skip = min(n, -gap)
                    if skip == n:
                        return
            elif gap > 0:
                if gap * period < _PAUSE_S:
                    self.lost += gap
                else:
                    self._clock.reset()     # bus pause: re-anchor
        self._seq_next = seq + n
        off = self._clock.update((seq + n - 1) * period, t_host) - self.origin
        self._fw_time = True
        wrap = _POS_WRAP_DEG
        ref_ok = math.isfinite(ref_pos)
        last = n - 1
        with self._lock:
            for i in range(skip, n):
                pm, spd, iq, idd, iqr = samples[i]
                p = pm * 0.001
                if ref_ok:
                    p += round((ref_pos - p) / wrap) * wrap
                self._write((seq + i) * period + off, p, spd,
                            slow if i == last else _NAN_SLOW,
                            _amps(iq), _amps(idd), _amps(iqr))

    def _time_from_stamp(self, t_host: float, fw_us: float) -> float:
        """Mode-4 µs stamp → host time (see module doc)."""
        prev = self._fw_prev
        self._fw_prev = fw_us
        if prev is None or not math.isfinite(fw_us):
            self._clock.reset()
            self._fw_time = False
            return t_host
        d = fw_us - prev
        if d < -0.5 * _FW_WRAP_US:
            d += _FW_WRAP_US
        if d == 0.0:
            self._dup_hold = _DUP_HOLDOFF
        elif self._dup_hold > 0:
            self._dup_hold -= 1
        if self._dup_hold > 0 or d < 0.0:
            self._clock.reset()
            self._fw_time = False
            return t_host
        # lost-sample count from the firmware period (EMA of normal steps);
        # gaps of a second or more are bus pauses, not lost samples.
        p = self._period_us
        if p > 0.0 and d > 1.5 * p:
            if d < _PAUSE_S * 1e6:
                self.lost += int(d / p + 0.5) - 1
            else:
                self._clock.reset()
        elif d > 0.0:
            self._period_us = d if p <= 0.0 else p + 0.02 * (d - p)
        self._fw_unwrapped += d
        fw_s = self._fw_unwrapped * 1e-6
        self._fw_time = True
        return fw_s + self._clock.update(fw_s, t_host)

    # ------------------------------------------------------------------
    # consumer side (web server threads)
    # ------------------------------------------------------------------

    @property
    def newest(self) -> int:
        return self._n

    @property
    def oldest(self) -> int:
        """Number of the oldest record still held (``newest + 1`` when empty)."""
        return max(self._base, self._n - self.capacity + 1)

    @property
    def fw_time(self) -> bool:
        return self._fw_time

    def rate_hz(self) -> float:
        now = time.perf_counter()
        dt = now - self._rate_t0
        if dt >= 0.25:
            n = self._n
            self._rate_hz = (n - self._rate_n0) / dt
            self._rate_n0 = n
            self._rate_t0 = now
        return self._rate_hz

    def _copy(self, first, count):
        """Bytes of records first … first+count-1 (caller holds the lock)."""
        cap, rs, buf = self.capacity, RECORD_SIZE, self._buf
        a = (first - 1) % cap
        b = a + count
        if b <= cap:
            return bytes(buf[a * rs:b * rs])
        return bytes(buf[a * rs:]) + bytes(buf[:(b - cap) * rs])

    def since(self, after: int, limit: int | None = None):
        """Records newer than sample number *after*.

        Returns ``(first_number, bytes)``.  If *after* is older than the ring
        holds, the batch starts at the oldest record.  With *limit*, only the
        oldest *limit* of those records are returned (the caller continues
        from ``first + count``).
        """
        with self._lock:
            n = self._n
            first = max(int(after) + 1, self.oldest)
            if first > n:
                return n + 1, b""
            count = n - first + 1
            if limit is not None and count > limit:
                count = int(limit)
            return first, self._copy(first, count)

    def _t_of(self, num):
        return _T_ONLY.unpack_from(self._buf, ((num - 1) % self.capacity) * RECORD_SIZE)[0]

    def last_seconds(self, seconds: float):
        """``(first_number, bytes)`` of the records within the last *seconds*."""
        with self._lock:
            n = self._n
            lo = self.oldest
            if lo > n:
                return n + 1, b""
            hi = n
            t_min = self._t_of(n) - float(seconds)
            while lo < hi:                      # records are time-ordered
                mid = (lo + hi) // 2
                if self._t_of(mid) < t_min:
                    lo = mid + 1
                else:
                    hi = mid
            return lo, self._copy(lo, n - lo + 1)

    def clear(self) -> None:
        """Drop all records; sample numbers keep counting."""
        with self._lock:
            self._base = self._n + 1

    def stream_header(self, first: int, count: int) -> bytes:
        flags = (FLAG_FW_TIME if self._fw_time else 0) | (FLAG_BURST if self.burst else 0)
        return STREAM_HEADER.pack(
            STREAM_MAGIC, first & 0xFFFFFFFF, count, self.lost & 0xFFFFFFFF,
            float(self.rate_hz()), RECORD_SIZE, flags,
        )


def records_to_csv(data: bytes, pole_pairs: float = 50.0, decimal_comma: bool = False,
                   t0: float | None = None) -> str:
    """CSV text (header + one row per record) from concatenated records.

    ``iq_A`` / ``id_A`` are the measured burst values; without a burst they
    are computed from the phase currents like the GUI (θe = position · p).
    PDO-rate columns stay empty in the burst rows between two PDO frames.
    ``decimal_comma`` writes ``;``-separated values with decimal commas for
    German Excel.  Time starts at 0 unless *t0* is given.
    """
    sep = ";" if decimal_comma else ","
    head = sep.join(["time_s"] + [c[1] for c in CHANNELS]) + "\n"
    if not data:
        return head
    k = math.pi / 180.0 * float(pole_pairs)
    fmt_row = sep.join(["%.7f", "%.4f"] + ["%.6g"] * (len(CHANNELS) - 1)) + "\n"
    isfinite = math.isfinite
    first_t = None
    rows = [head]
    for rec in RECORD.iter_unpack(data):
        if first_t is None:
            first_t = rec[0] if t0 is None else t0
        iq, idd = rec[15], rec[16]
        if not isfinite(iq):
            pos, ia, ib = rec[1], rec[3], rec[4]
            if isfinite(ia) and isfinite(ib) and isfinite(pos):
                th = pos * k
                s, c = math.sin(th), math.cos(th)
                iq = -ia * s + ib * c
                idd = ia * c + ib * s
        rows.append(fmt_row % ((rec[0] - first_t,) + rec[1:15] + (iq, idd, rec[17])))
    text = "".join(rows).replace("nan", "")
    if decimal_comma:
        text = text.replace(".", ",")
    return text
