"""
Motor Inertia Identification Test

Applies equal +/− torque bursts in torque mode and fits a linear ω(t)
on the unsaturated rise of each ramp:

    J = τ / α,   α = dω/dt

The window stops when acceleration collapses (speed limit / current
saturation). A fixed 8–25 ms window used to swallow that knee at high
torque and report a larger J for a larger setpoint.

    J [kg·m²]  → displayed as g·cm² (×1e7) for object 0x6633

Drives with the 10 kHz recorder (STM32) use the recorder instead: a light rotor passes 600 rpm in 3 ms, which is only 3 bus
samples but 30 recorder samples. The bursts and their braking are fitted
together with the measured Iq, which also removes the friction from J.

Run as administrator: ADAPTER=\\Device\\NPF_{...} python test_inertia_identification.py
"""

import os
import sys
import time
import numpy as np
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))
from hdrive_etc import HDriveETC, Mode
from hdrive_etc.protocol import WEBUI_DEBUG_MODE


class InertiaIdentificationTest:
    """Identify rotational inertia via bidirectional torque-step ramps."""

    TORQUE_MNM = int(os.environ.get("TORQUE_MNM", 200))
    CAPTURE_DURATION = float(os.environ.get("CAPTURE_DURATION_MS", 500)) / 1000.0
    # Torque mode has no speed limit: a burst ends (and the rotor is braked) once |n| passes this.
    # A bare rotor at 200 mNm would otherwise run into the 4000 rpm overspeed fault within ~20 ms.
    MAX_RPM = float(os.environ.get("MAX_RPM", 600))
    SCOPE_PAIRS = 3            # ± bursts with the 10 kHz recorder; cogging and angle error average out
    SCOPE_LATENCY_S = 0.003    # torque command to current, as seen by the host
    SCOPE_MAX_SPREAD = 0.2     # largest difference between the + and − result

    def __init__(self, motor_or_adapter, output_file: str = None):
        if isinstance(motor_or_adapter, str):
            self.adapter = motor_or_adapter
            self.motor = None
            self._external_motor = False
        elif isinstance(motor_or_adapter, HDriveETC):
            self.adapter = None
            self.motor = motor_or_adapter
            self._external_motor = True
        else:
            self.adapter = None
            self.motor = None
            self._external_motor = False

        self.output_file = output_file
        self.timestamps = []
        self.velocities = []
        self.positions = []
        self.abort_event = None
        self._ramps = []
        self._bursts = []
        self._km = 0.0
        self.fail_reason = None

    def setup(self) -> bool:
        if self._external_motor:
            return True
        try:
            self.motor = HDriveETC(
                adapter=self.adapter,
                slave_index=0,
                cycle_time_ms=0.02,
            )
            self.motor.connect()
            time.sleep(0.5)
            self.motor.set_mode(Mode.TORQUE)
            self.motor.enable()
            time.sleep(0.2)
            return True
        except Exception as exc:
            print(f"[ERROR] Setup failed: {exc}")
            return False

    def teardown(self):
        if self.motor and not self._external_motor:
            try:
                self.motor.set_mode(Mode.STOP)
                time.sleep(0.1)
                self.motor.disconnect()
            except Exception:
                pass

    def _aborted(self) -> bool:
        return bool(self.abort_event and self.abort_event.is_set())

    @staticmethod
    def _unwrap_deg(pos_deg):
        p = np.asarray(pos_deg, dtype=float)
        if len(p) < 2:
            return p
        d = np.diff(p)
        d = (d + 180.0) % 360.0 - 180.0
        return np.concatenate(([p[0]], p[0] + np.cumsum(d)))

    def _wait_enabled(self, timeout_s=1.5):
        """After a mode change the drive runs its enable pre-roll first; wait for Operation enabled."""
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s:
            if self._aborted():
                return
            if (int(self.motor.get_status().get("status") or 0) & 0x6F) == 0x27:
                return
            time.sleep(0.005)

    def _brake(self, torque_mNm, timeout_s=0.3, rpm_eps=30.0):
        """Counter-torque until the rotor is (almost) still, instead of coasting on friction."""
        mag = abs(float(torque_mNm))
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s and not self._aborted():
            v = float(self.motor.get_velocity())
            if abs(v) < rpm_eps:
                break
            self.motor.set_torque(int(-mag if v > 0 else mag))
            time.sleep(0.0005)
        self.motor.set_torque(0)

    def _wait_almost_still(self, timeout_s=0.45, rpm_eps=35.0):
        self.motor.set_torque(0)
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s:
            if self._aborted():
                return
            if abs(self.motor.get_velocity()) < rpm_eps:
                break
            time.sleep(0.004)
        time.sleep(0.04)

    def _webui_debug(self, st):
        dbg = st.get("debug_values")
        mode = getattr(self.motor, "_target_debug_outputs", None)
        webui = bool(mode) and int(mode[0]) == WEBUI_DEBUG_MODE
        if webui and dbg is not None and len(dbg) > 6:
            return dbg
        return None

    def _actual_torque_mNm(self, st, cmd_mNm):
        """Web-UI debug [6] is actual torque in mNm; otherwise the command."""
        dbg = self._webui_debug(st)
        if dbg is not None:
            return float(dbg[6])
        return float(cmd_mNm)

    def _extract_sample(self, st, cmd_mNm):
        """Position (deg), velocity (RPM), torque (mNm), optional firmware µs."""
        p = float(st.get("position") or 0.0)
        # CiA PDO velocity is °/s. Not debug [2]: °/s or RPM, depending on the firmware.
        rpm = float(st.get("velocity") or 0.0) / 6.0
        t_us = None
        dbg = self._webui_debug(st)
        if dbg is not None:
            p_dbg, t0 = float(dbg[1]), float(dbg[0])
            if np.isfinite(p_dbg):
                p = p_dbg
            if np.isfinite(t0) and t0 > 1000.0:
                t_us = t0
        return t_us, p, rpm, self._actual_torque_mNm(st, cmd_mNm)

    def _capture_burst(self, torque_mNm, t_offset):
        """Record unique PDO samples during one constant-torque burst."""
        t_perf, t_us, pos, rpm, tau = [], [], [], [], []
        last_key = None
        self.motor.set_torque(int(torque_mNm))
        start = time.perf_counter()
        while (time.perf_counter() - start) < self.CAPTURE_DURATION:
            if self._aborted():
                self.motor.set_torque(0)
                return [], [], [], []
            st = self.motor.get_status()
            fw_us, p, v_rpm, tau_mNm = self._extract_sample(st, torque_mNm)
            key = round(fw_us) if fw_us is not None else (round(p, 4), round(v_rpm, 3))
            if key != last_key:
                last_key = key
                t_perf.append(t_offset + (time.perf_counter() - start))
                t_us.append(fw_us)
                pos.append(p)
                rpm.append(v_rpm)
                tau.append(tau_mNm)
                if self.MAX_RPM > 0 and abs(v_rpm) > self.MAX_RPM:
                    break
            time.sleep(0.00015)
        self._brake(torque_mNm)
        if len(pos) < 8:
            return [], [], [], []
        if all(x is not None for x in t_us):
            fw = np.asarray(t_us, dtype=float)
            d = np.diff(fw)
            wrap = np.where(d < -1e6)[0]
            if len(wrap):
                fw[wrap[0] + 1 :] += 2.0 ** 32
            t_s = (fw - fw[0]) * 1e-6 + t_offset
            return list(t_s), pos, rpm, tau
        return t_perf, pos, rpm, tau

    # ------------------------------------------------------------------ 10 kHz recorder
    @staticmethod
    def _decode_records(data):
        """t [s], position [rad], Iq [A] of the recorder records that carry a burst sample."""
        rec = np.frombuffer(data, dtype=np.dtype([("d", "<f8", 2), ("f", "<f4", 16)]))
        t, pos, iq = rec["d"][:, 0], np.radians(rec["d"][:, 1]), rec["f"][:, 13].astype(float)
        ok = np.isfinite(t) & np.isfinite(pos) & np.isfinite(iq)
        return t[ok], pos[ok], iq[ok]

    def _scope_motion(self):
        """Speed [rad/s] and acceleration [rad/s²] from the last 2 ms of the recorder."""
        t, pos, _iq = self._decode_records(self.motor.scope.last_seconds(0.002)[1])
        if len(t) < 9:
            return float(self.motor.get_velocity()) * 2.0 * np.pi / 60.0, 0.0
        a, b, _c = np.polyfit(t - t[-1], pos, 2)
        return float(b), float(2.0 * a)

    def _scope_burst(self, torque_mNm):
        """One burst: accelerate to MAX_RPM (or CAPTURE_DURATION), brake to standstill. (t, pos, iq) or None."""
        scope, sign = self.motor.scope, 1.0 if torque_mNm >= 0 else -1.0
        w_max = self.MAX_RPM * 2.0 * np.pi / 60.0 if self.MAX_RPM > 0 else float("inf")
        first = scope.newest
        t0 = time.perf_counter()
        self.motor.set_torque(int(torque_mNm))
        while time.perf_counter() - t0 < self.CAPTURE_DURATION and not self._aborted():
            w, a = self._scope_motion()
            if sign * w + max(0.0, sign * a) * self.SCOPE_LATENCY_S > w_max:
                break
            time.sleep(0.0003)
        t_acc = time.perf_counter() - t0
        self.motor.set_torque(int(-torque_mNm))
        t1 = time.perf_counter()
        time.sleep(min(self.SCOPE_LATENCY_S, t_acc))        # the brake current has to arrive first
        while time.perf_counter() - t1 < 1.5 * t_acc + 0.02 and not self._aborted():
            w, a = self._scope_motion()
            if sign * w + min(0.0, sign * a) * self.SCOPE_LATENCY_S <= 0.0:
                break
            time.sleep(0.0003)
        self.motor.set_torque(0)
        time.sleep(0.02)
        t, pos, iq = self._decode_records(scope.since(first)[1])
        self._wait_almost_still()
        return (t, pos, iq) if len(t) >= 40 else None

    def _capture_scope(self) -> bool:
        """± bursts with the 10 kHz recorder. False when the drive has no recorder data."""
        scope = getattr(self.motor, "scope", None)
        if scope is None or not getattr(scope, "burst", False):
            return False
        self._km = float(self.motor.read_sdo(0x6630, 0x00, data_type="i") or 0) * 1e-3
        if self._km <= 0.0:
            return False
        torque = abs(self.TORQUE_MNM)
        for i in range(self.SCOPE_PAIRS):
            peak = 0.0
            for sign in (1.0, -1.0):
                if self._aborted():
                    return True
                b = self._scope_burst(sign * torque)
                if b is None:
                    return bool(self._bursts)
                self._bursts.append((sign, *b))
                e = self._burst_equation(sign, *b, self._km)
                peak = max(peak, e["peak"] * 60.0 / (2.0 * np.pi) if e else 0.0)
            if 0 < self.MAX_RPM < 0.8 * peak:
                torque *= self.MAX_RPM / peak    # too quick for the host to stop at MAX_RPM: less torque
        return True

    @staticmethod
    def _burst_equation(sign, t, pos, iq, km):
        """Momentum balance J ω + c·sign(ω)·t + k = ∫ km·Iq dt over one burst.

        No derivative of the speed is needed. ω is the position difference over ±0.5 ms;
        the impulse is averaged over the same window, so both sides see the same filter.
        """
        h = 5
        t = t - t[0]
        if len(t) < 40 or np.any(np.diff(t) <= 0):
            return None
        imp = km * np.concatenate(([0.0], np.cumsum(np.diff(t) * 0.5 * (iq[1:] + iq[:-1]))))
        area = np.concatenate(([0.0], np.cumsum(np.diff(t) * 0.5 * (imp[1:] + imp[:-1]))))
        dt = t[2 * h:] - t[:-2 * h]
        w = (pos[2 * h:] - pos[:-2 * h]) / dt
        imp = (area[2 * h:] - area[:-2 * h]) / dt
        tau_avg = np.convolve(km * iq, np.ones(2 * h + 1) / (2 * h + 1), "valid")
        tm = t[h:-h]
        top = int(np.argmax(sign * w))
        peak = float(sign * w[top])
        if peak < 8.0:
            return None
        slow = np.where(sign * w < max(3.0, 0.1 * peak))[0]
        i0 = int(slow[slow < top][-1]) + 1 if np.any(slow < top) else 0
        i1 = int(slow[slow > top][0]) if np.any(slow > top) else len(w)
        if top - i0 < 8 or i1 - top < 8:
            return None
        return {"sign": sign, "t": tm, "w": w, "imp": imp, "tau_avg": tau_avg, "i0": i0, "top": top, "i1": i1, "peak": peak}

    @staticmethod
    def _solve_bursts(eqs):
        """Least squares over all bursts for J, the friction c, the delay between angle and current
        (0.1 ms is 10 % of a 1 ms ramp) and one offset per burst. Returns (J, c, R² of the speed)."""
        n = len(eqs)
        rows, rhs, off = [], [], []
        for k, e in enumerate(eqs):
            s = slice(e["i0"], e["i1"])
            m = np.zeros((e["i1"] - e["i0"], 3 + n))
            m[:, 0], m[:, 1], m[:, 2], m[:, 3 + k] = e["w"][s], e["sign"] * e["t"][s], e["tau_avg"][s], 1.0
            rows.append(m)
            rhs.append(e["imp"][s])
            off.append(np.full(len(m), k))
        a, y, off = np.vstack(rows), np.concatenate(rhs), np.concatenate(off)
        p = np.linalg.lstsq(a, y, rcond=None)[0]
        j, c = float(p[0]), float(p[1])
        if j <= 0.0:
            return j, c, 0.0
        res = (y - a @ p) / j
        w = a[:, 0]
        tot = sum(float(np.sum((w[off == k] - w[off == k].mean()) ** 2)) for k in range(n))
        return j, c, 1.0 - float(np.sum(res ** 2)) / tot if tot > 0 else 0.0

    def _analyze_scope(self) -> dict | None:
        eqs, t_plot = [], 0.0
        self.timestamps, self.velocities, self.positions = [], [], []
        fits = []
        for sign, t, pos, iq in self._bursts:
            e = self._burst_equation(sign, t, pos, iq, self._km)
            if e is None:
                continue
            eqs.append(e)
            if len(eqs) > 2:
                continue                     # the plot shows the first + and − burst
            rise = slice(e["i0"], e["top"] + 1)
            slope, icpt = np.polyfit(e["t"][rise], e["w"][rise], 1)
            shift = t_plot - e["t"][0]
            fits.append({"t0": float(e["t"][e["i0"]] + shift), "t1": float(e["t"][e["top"]] + shift),
                         "slope": float(slope), "intercept": float(icpt - slope * shift)})
            step = max(1, len(e["t"]) // 1500)
            self.timestamps.extend((e["t"][::step] + shift).tolist())
            self.velocities.extend((e["w"][::step] * 60.0 / (2.0 * np.pi)).tolist())
            t_plot = self.timestamps[-1] + 0.005
        plus = [e for e in eqs if e["sign"] > 0]
        minus = [e for e in eqs if e["sign"] < 0]
        if not plus or not minus:
            self.fail_reason = ("The shaft hardly moved. Check that it is free to turn, that motor power is on, "
                                "or raise the test torque.")
            return None
        j, c, r2 = self._solve_bursts(eqs)
        jp, jm = self._solve_bursts(plus)[0], self._solve_bursts(minus)[0]
        if j <= 0.0 or r2 < 0.9 or abs(jp - jm) > self.SCOPE_MAX_SPREAD * j:
            self.fail_reason = (f"The bursts do not agree (+ {jp * 1e7:.0f} / \u2212 {jm * 1e7:.0f} g\u00B7cm\u00B2, "
                                f"R\u00B2 {r2:.2f}). Check that the shaft turns freely both ways and try another test torque.")
            return None
        accel = [abs(np.polyfit(e["t"][e["i0"]:e["top"] + 1], e["w"][e["i0"]:e["top"] + 1], 1)[0]) for e in eqs]
        tau = [abs(float(np.median(e["tau_avg"][e["i0"]:e["top"] + 1]))) for e in eqs]
        return {
            "inertia_gcm2": float(round(j * 1e7, 1)),
            "inertia_plus_gcm2": float(round(jp * 1e7, 1)),
            "inertia_minus_gcm2": float(round(jm * 1e7, 1)),
            "acceleration_rad_s2": float(round(np.mean(accel), 2)),
            "damping_unms_rad": 0.0,
            "friction_mNm": float(round(c * 1e3, 1)),
            "torque_mNm": self.TORQUE_MNM,
            "torque_used_mNm": float(round(np.mean(tau) * 1e3, 1)),
            "r_squared": float(round(r2, 4)),
            "n_ramps": len(eqs),
            "peak_velocity_rpm": float(round(max(e["peak"] for e in eqs) * 60.0 / (2.0 * np.pi), 2)),
            "fit_slope": fits[0]["slope"],
            "fit_intercept": fits[0]["intercept"],
            "trim_start": fits[0]["t0"],
            "trim_end": fits[0]["t1"],
            "fits": fits,
            "source": "scope",
        }

    def capture_acceleration(self):
        """+/− torque bursts. 10 kHz recorder of the drive if it has one, else EtherCAT sampling."""
        self.timestamps = []
        self.velocities = []
        self.positions = []
        self._ramps = []
        self._bursts = []
        self.fail_reason = None

        if self.motor is not None:
            try:
                self.motor.set_torque(0)
                self.motor.set_mode(Mode.TORQUE)
                self.motor.clear_controlword()
                self._wait_enabled()
            except Exception:
                pass
            if self._capture_scope():
                return

        t_cursor = 0.0
        for sign in (1.0, -1.0):
            if self._aborted():
                return
            t_b, p_b, v_b, tau_b = self._capture_burst(sign * self.TORQUE_MNM, t_cursor)
            if len(t_b) >= 8:
                self._ramps.append(
                    {
                        "sign": sign,
                        "t": np.array(t_b),
                        "pos": np.array(p_b),
                        "rpm": np.array(v_b),
                        "tau_mNm": np.array(tau_b),
                    }
                )
                self.timestamps.extend(t_b)
                self.velocities.extend(v_b)
                self.positions.extend(p_b)
                t_cursor = t_b[-1] + 0.02
            self._wait_almost_still()
            t_cursor = (self.timestamps[-1] + 0.05) if self.timestamps else t_cursor + 0.05

    @staticmethod
    def _r2(y, pred):
        y = np.asarray(y, dtype=float)
        pred = np.asarray(pred, dtype=float)
        ss_res = float(np.sum((y - pred) ** 2))
        ss_tot = float(np.sum((y - np.mean(y)) ** 2))
        return 1.0 - ss_res / ss_tot if ss_tot > 1e-18 else 0.0

    @staticmethod
    def _boxcar(x, n):
        x = np.asarray(x, dtype=float)
        n = max(1, int(n))
        if n % 2 == 0:
            n += 1
        if n < 3 or len(x) < n:
            return x
        return np.convolve(x, np.ones(n) / n, mode="same")

    @staticmethod
    def _clean_series(t, pos_deg, rpm, tau_mNm=None):
        t = np.asarray(t, dtype=float)
        pos_deg = np.asarray(pos_deg, dtype=float)
        rpm = np.asarray(rpm, dtype=float)
        order = np.argsort(t)
        t, pos_deg, rpm = t[order], pos_deg[order], rpm[order]
        keep = np.concatenate(([True], np.diff(t) > 1e-6))
        t, pos_deg, rpm = t[keep], pos_deg[keep], rpm[keep]
        tau = None
        if tau_mNm is not None:
            tau = np.asarray(tau_mNm, dtype=float)[order][keep]
        return t, pos_deg, rpm, tau

    @staticmethod
    def _omega_lookback(t, pos_rad, min_dt):
        """ω from Δθ/Δt over at least min_dt — avoids 0.1° / µs spikes."""
        n = len(t)
        t_out, w_out = [], []
        k = 0
        for i in range(1, n):
            while (k + 1) < i and (t[i] - t[k + 1]) >= min_dt:
                k += 1
            dt = t[i] - t[k]
            if dt >= (0.5 * min_dt) and dt > 1e-6:
                t_out.append(0.5 * (t[i] + t[k]))
                w_out.append((pos_rad[i] - pos_rad[k]) / dt)
        if len(w_out) < 4:
            return None, None
        return np.asarray(t_out), np.asarray(w_out)

    def _fit_one_ramp(self, t, pos_deg, rpm, torque_mNm, tau_mNm=None) -> dict | None:
        """Fit J = τ/α on the unsaturated rise only.

        Consecutive PDO samples are 0.1° and timestamped in Python, so
        dθ/dt on neighbours is dominated by quantization and jitter.
        Window on a lookback / PDO speed signal, then fit θ(t) = ½αt².
        """
        t, pos_deg, rpm, tau_mNm = self._clean_series(t, pos_deg, rpm, tau_mNm)
        if len(t) < 8:
            return None
        t = t - t[0]
        pos_rad = self._unwrap_deg(pos_deg) * (np.pi / 180.0)
        dt = float(np.median(np.diff(t)))
        if not np.isfinite(dt) or dt <= 0:
            return None

        sign = float(np.sign(torque_mNm) or 1.0)
        min_dt = float(np.clip(max(3.0 * dt, 0.0006), 0.0006, 0.0015))
        t_lb, w_lb = self._omega_lookback(t, pos_rad, min_dt)
        w_pdo = rpm * (2.0 * np.pi / 60.0)

        def _peak_and_window(tt, ww):
            dt_tt = float(np.median(np.diff(tt))) if len(tt) > 1 else dt
            w_dir = self._boxcar(ww * sign, max(3, int(0.001 / max(dt_tt, 1e-6))))
            w_peak = float(np.percentile(w_dir, 98))
            if w_peak < 0.15:
                return None
            moving = np.where(w_dir > 0.2 * w_peak)[0]
            i_move = int(moving[0]) if len(moving) else 0
            # Stay on the constant-α rise (before vmax). Extend a short
            # rise to ≥4 ms only while still below 85 % of peak.
            cross = np.where(w_dir >= 0.60 * w_peak)[0]
            i_lim = int(cross[0]) if len(cross) else (len(w_dir) - 1)
            i_min = i_move + max(4, int(0.004 / max(dt_tt, 1e-6)))
            i_min = min(i_min, len(w_dir) - 1)
            if w_dir[i_min] < 0.85 * w_peak:
                i_lim = max(i_lim, i_min)
            i_cap = i_move + max(5, int(0.030 / max(dt_tt, dt)))
            i1 = min(i_lim, i_cap, len(w_dir) - 1)
            i0 = i_move + int(0.0008 / max(dt_tt, dt))
            if (i1 - i0 + 1) < 6:
                i0 = max(0, i1 - 8)
            if (i1 - i0 + 1) < 4:
                return None
            return float(tt[i0]), float(tt[i1]), w_peak

        win = None
        if t_lb is not None:
            win = _peak_and_window(t_lb, w_lb)
        if win is None:
            win = _peak_and_window(t, w_pdo)
        if win is None:
            return None
        t0, t1, _w_peak = win

        msk = (t >= (t0 - 0.5 * dt)) & (t <= (t1 + 0.5 * dt))
        tw, pw = t[msk], pos_rad[msk]
        slope = None
        intercept = None
        r2 = 0.0
        if len(tw) >= 5:
            coef_q = np.polyfit(tw, pw, 2)
            alpha = 2.0 * float(coef_q[0])
            if np.sign(alpha) == sign and abs(alpha) >= 1e-3:
                slope = alpha
                intercept = float(coef_q[1])
                r2 = self._r2(pw, np.polyval(coef_q, tw))

        def _lin(tt, ww):
            if tt is None or len(tt) < 4:
                return None
            mm = (tt >= (t0 - 0.5 * dt)) & (tt <= (t1 + 0.5 * dt))
            if int(np.count_nonzero(mm)) < 4:
                return None
            coef = np.polyfit(tt[mm], ww[mm], 1)
            s = float(coef[0])
            if np.sign(s) != sign or abs(s) < 1e-3:
                return None
            return s, float(coef[1]), self._r2(ww[mm], np.polyval(coef, tt[mm]))

        lin = _lin(t_lb, w_lb) or _lin(t, w_pdo)
        if slope is None:
            if lin is None:
                return None
            slope, intercept, r2 = lin
        elif lin is not None:
            r2 = max(r2, lin[2])

        if abs(slope) < 1e-3 or r2 < 0.55:
            return None

        tau_nm = abs(float(torque_mNm)) * 1e-3 * sign
        tau_used_mNm = abs(float(torque_mNm))
        if tau_mNm is not None and len(tau_mNm) == len(t) and int(np.count_nonzero(msk)):
            tau_med = float(np.median(tau_mNm[msk]))
            if abs(tau_med) > 0.25 * abs(float(torque_mNm)):
                tau_nm = tau_med * 1e-3
                tau_used_mNm = abs(tau_med)

        inertia_kgm2 = tau_nm / slope
        if inertia_kgm2 <= 0:
            return None

        return {
            "inertia_gcm2": inertia_kgm2 * 1e7,
            "acceleration_rad_s2": slope,
            "damping_unms_rad": 0.0,
            "r_squared": float(r2),
            "fit_slope": slope,
            "fit_intercept": intercept,
            "trim_start": t0,
            "trim_end": t1,
            "torque_used_mNm": float(tau_used_mNm),
        }

    def analyze_inertia(self) -> dict | None:
        if self._bursts:
            return self._analyze_scope()
        if not self._ramps and len(self.timestamps) >= 30:
            self._ramps = [
                {
                    "sign": 1.0 if self.TORQUE_MNM >= 0 else -1.0,
                    "t": np.array(self.timestamps),
                    "pos": np.array(self.positions or self.timestamps),
                    "rpm": np.array(self.velocities),
                    "tau_mNm": None,
                }
            ]
        if not self._ramps:
            return None

        results = []
        plot_fits = []
        for ramp in self._ramps:
            one = self._fit_one_ramp(
                ramp["t"],
                ramp["pos"],
                ramp["rpm"],
                ramp["sign"] * self.TORQUE_MNM,
                ramp.get("tau_mNm"),
            )
            if one is None:
                continue
            t_abs0 = float(ramp["t"][0])
            one["trim_start"] = t_abs0 + one["trim_start"]
            one["trim_end"] = t_abs0 + one["trim_end"]
            one["sign"] = ramp["sign"]
            results.append(one)
            plot_fits.append(
                {
                    "t0": one["trim_start"],
                    "t1": one["trim_end"],
                    "slope": one["fit_slope"],
                    "intercept": one["fit_intercept"] - one["fit_slope"] * t_abs0,
                }
            )

        if not results:
            return None
        if len(results) < len(self._ramps):
            return None                      # one direction not usable: at 1 ms per sample the other one is luck

        weights = np.array([max(r["r_squared"], 0.05) for r in results])
        j_vals = np.array([r["inertia_gcm2"] for r in results])
        a_vals = np.array([abs(r["acceleration_rad_s2"]) for r in results])
        inertia = float(np.average(j_vals, weights=weights))
        accel = float(np.average(a_vals, weights=weights))
        r2 = float(np.average([r["r_squared"] for r in results], weights=weights))

        plus = next((r["inertia_gcm2"] for r in results if r["sign"] > 0), None)
        minus = next((r["inertia_gcm2"] for r in results if r["sign"] < 0), None)
        tau_used = float(np.mean([r["torque_used_mNm"] for r in results]))

        v_rpm = np.array(self.velocities) if self.velocities else np.array([0.0])
        first = results[0]
        return {
            "inertia_gcm2": float(round(inertia, 1)),
            "inertia_plus_gcm2": None if plus is None else float(round(plus, 1)),
            "inertia_minus_gcm2": None if minus is None else float(round(minus, 1)),
            "acceleration_rad_s2": float(round(accel, 2)),
            "damping_unms_rad": 0.0,
            "torque_mNm": self.TORQUE_MNM,
            "torque_used_mNm": float(round(tau_used, 1)),
            "r_squared": float(round(r2, 4)),
            "n_ramps": len(results),
            "peak_velocity_rpm": float(round(np.max(np.abs(v_rpm)), 2)),
            "fit_slope": float(first["fit_slope"]),
            "fit_intercept": float(plot_fits[0]["intercept"]),
            "trim_start": float(first["trim_start"]),
            "trim_end": float(first["trim_end"]),
            "fits": plot_fits,
            "source": "ethercat",
        }

    def run_all_tests(self) -> bool:
        if not self.setup():
            return False
        try:
            self.capture_acceleration()
            if not self.timestamps and not self._bursts:
                print("[ERROR] No data captured")
                return False
            metrics = self.analyze_inertia()
            if metrics is None:
                print(f"[ERROR] Analysis failed. {self.fail_reason or ''}")
                return False
            print(f"Inertia: {metrics['inertia_gcm2']:.1f} g\u00B7cm²")
            print(f"Accel:   {metrics['acceleration_rad_s2']:.2f} rad/s^2")
            print(f"R^2:     {metrics['r_squared']:.4f}")
            return True
        except Exception as exc:
            print(f"[ERROR] Test failed: {exc}")
            return False
        finally:
            self.teardown()


def _simulate_ramp(j_gcm2, torque_mNm, fs=1000.0, t_cap=0.5, rpm_max=3000.0, noise=0.0):
    """Constant-torque ramp with optional speed limit (for unit checks)."""
    j = j_gcm2 * 1e-7
    tau = torque_mNm * 1e-3
    n = int(t_cap * fs)
    dt = 1.0 / fs
    w_max = rpm_max * (2.0 * np.pi / 60.0)
    t = np.arange(n, dtype=float) * dt
    w = 0.0
    pos = 0.0
    ws = np.empty(n)
    poss = np.empty(n)
    rng = np.random.default_rng(0)
    for i in range(n):
        a = tau / j
        w = float(np.clip(w + a * dt, -w_max, w_max))
        pos += w * dt
        ws[i] = w
        poss[i] = pos + (rng.normal(0.0, noise) if noise else 0.0)
    rpm = ws * 60.0 / (2.0 * np.pi)
    return t, poss * 180.0 / np.pi, rpm


def _self_check_torque_independence():
    """J must not climb with setpoint when the only extra effect is vmax."""
    tester = InertiaIdentificationTest(None)
    j_true = 200.0
    estimates = []
    for tq in (80, 200, 400, 800):
        tester.TORQUE_MNM = tq
        ramps = []
        t_off = 0.0
        for sign in (1.0, -1.0):
            t, pos, rpm = _simulate_ramp(j_true, sign * tq, rpm_max=2500.0)
            ramps.append(
                {
                    "sign": sign,
                    "t": t + t_off,
                    "pos": pos,
                    "rpm": rpm,
                    "tau_mNm": np.full_like(t, sign * tq),
                }
            )
            t_off += t[-1] + 0.05
        tester._ramps = ramps
        tester.timestamps = list(np.concatenate([r["t"] for r in ramps]))
        tester.velocities = list(np.concatenate([r["rpm"] for r in ramps]))
        tester.positions = list(np.concatenate([r["pos"] for r in ramps]))
        m = tester.analyze_inertia()
        if m is None:
            raise SystemExit(f"analysis failed at {tq} mNm")
        estimates.append((tq, m["inertia_gcm2"]))
        err = abs(m["inertia_gcm2"] - j_true) / j_true
        if err > 0.08:
            raise SystemExit(
                f"J={m['inertia_gcm2']:.1f} at {tq} mNm, expected {j_true} (err {err:.1%})"
            )
    js = [j for _, j in estimates]
    if max(js) / min(js) > 1.08:
        raise SystemExit(f"J still depends on torque: {estimates}")
    return estimates


def _self_check_quantized_jitter():
    """CiA position is 0.1° and Python timestamps jitter — must still fit."""
    tester = InertiaIdentificationTest(None)
    j_true = 200.0
    rng = np.random.default_rng(2)
    estimates = []
    for tq in (80, 200, 400, 800):
        tester.TORQUE_MNM = tq
        ramps = []
        t_off = 0.0
        for sign in (1.0, -1.0):
            t, pos, rpm = _simulate_ramp(j_true, sign * tq, fs=1.0 / 0.00015, rpm_max=2500.0)
            pos_q = np.round(np.asarray(pos) / 0.1) * 0.1
            t_j = np.sort(t + rng.normal(0.0, 4e-5, size=t.shape))
            t_j[0] = t[0]
            if len(t_j) > 20:
                t_j[20] = t_j[19]
            ramps.append(
                {
                    "sign": sign,
                    "t": t_j + t_off,
                    "pos": pos_q,
                    "rpm": rpm,
                    "tau_mNm": np.full_like(t, sign * tq),
                }
            )
            t_off += t[-1] + 0.05
        tester._ramps = ramps
        tester.timestamps = list(np.concatenate([r["t"] for r in ramps]))
        tester.velocities = list(np.concatenate([r["rpm"] for r in ramps]))
        tester.positions = list(np.concatenate([r["pos"] for r in ramps]))
        m = tester.analyze_inertia()
        if m is None:
            raise SystemExit(f"quantized analysis failed at {tq} mNm")
        estimates.append((tq, m["inertia_gcm2"]))
        err = abs(m["inertia_gcm2"] - j_true) / j_true
        if err > 0.15:
            raise SystemExit(
                f"quantized J={m['inertia_gcm2']:.1f} at {tq} mNm, expected {j_true} (err {err:.1%})"
            )
    return estimates


def _simulate_burst(j_gcm2, torque_mNm, friction_mNm, rng, km=0.237, fs=10000.0, w_max=62.8):
    """Accelerate and brake as the recorder sees it: angle noise, cogging, current rise 0.3 ms."""
    j, sign = j_gcm2 * 1e-7, np.sign(torque_mNm)
    w = pos = i = 0.0
    t, ps, cur = [], [], []
    cmd, end = 0.0, int(3.0 * fs)
    for k in range(end):
        if k == 20:
            cmd = torque_mNm * 1e-3 / km
        if sign * w >= w_max:
            cmd = -torque_mNm * 1e-3 / km
        if k > 20 and cmd * sign < 0 and sign * w <= 0:
            cmd, end = 0.0, k + 100
        if k >= end:
            break
        i += (cmd - i) / fs / 0.0003
        m = km * i + 0.010 * np.sin(200.0 * pos) - np.sign(w) * friction_mNm * 1e-3
        w += m / j / fs
        pos += w / fs
        t.append(k / fs)
        ps.append(pos + np.radians(rng.normal(0.0, 0.01)))
        cur.append(i + rng.normal(0.0, 0.02))
    return np.asarray(t), np.asarray(ps), np.asarray(cur)


def _self_check_scope():
    """10 kHz recorder: J within 5 % for light and heavy rotors, friction does not leak into J."""
    rng = np.random.default_rng(3)
    out = []
    for j_true, tq, fric in ((97, 200, 10), (97, 600, 10), (216, 200, 20), (1000, 200, 40), (5000, 200, 40)):
        tester = InertiaIdentificationTest(None)
        tester.TORQUE_MNM, tester._km = tq, 0.237
        tester._bursts = [(s, *_simulate_burst(j_true, s * tq, fric, rng)) for _ in range(3) for s in (1.0, -1.0)]
        m = tester.analyze_inertia()
        if m is None:
            raise SystemExit(f"recorder analysis failed at J {j_true}: {tester.fail_reason}")
        if abs(m["inertia_gcm2"] - j_true) > 0.05 * j_true or abs(m["friction_mNm"] - fric) > 15.0:
            raise SystemExit(f"recorder J={m['inertia_gcm2']} friction {m['friction_mNm']}, expected {j_true} / {fric} at {tq} mNm")
        out.append((j_true, tq, m["inertia_gcm2"], m["friction_mNm"]))
    tester = InertiaIdentificationTest(None)          # a blocked shaft gives an error, not a number
    tester._km = 0.237
    t = np.arange(400) * 1e-4
    tester._bursts = [(s, t, np.radians(rng.normal(0.0, 0.01, 400)), np.full(400, s)) for s in (1.0, -1.0)]
    if tester.analyze_inertia() is not None or not tester.fail_reason:
        raise SystemExit("a blocked shaft must fail")
    return out


if __name__ == "__main__":
    if os.environ.get("INERTIA_SELFTEST"):
        print("10 kHz recorder ok:", _self_check_scope())
        est = _self_check_torque_independence()
        print("torque independence ok:", est)
        est_q = _self_check_quantized_jitter()
        print("quantized/jitter ok:", est_q)
        sys.exit(0)
    adapter = os.environ.get("ADAPTER", None)
    tester = InertiaIdentificationTest(adapter)
    success = tester.run_all_tests()
    sys.exit(0 if success else 1)
