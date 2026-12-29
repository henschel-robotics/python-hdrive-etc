"""
Motor closed-loop frequency response (Bode of T = actual / commanded).

Position: CSP sine on θ*. Velocity: CSV sine on ω*. Current: firmware Id sine
at PWM rate (mode −15, DEBUG2 = frequency in centihertz), dumped via debug PDO 5.
"""

import math
import os
import sys
import time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path
from datetime import datetime

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))
from hdrive_etc import HDriveETC, Mode


def _fit_sine(t, y, frequency):
    """Least-squares y ≈ offset + B cos(ωt) + C sin(ωt).

    Amplitude R = hypot(B, C). Phase is relative to sin(ωt):
    y = offset + R sin(ωt + φ) with φ = atan2(B, C).
    """
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    n = t.size
    if n < 8 or frequency <= 0:
        return 0.0, 0.0
    w = 2.0 * math.pi * frequency
    a = np.column_stack((np.ones(n), np.cos(w * t), np.sin(w * t)))
    coeff, *_ = np.linalg.lstsq(a, y, rcond=None)
    _offset, b, c = coeff
    amp = math.hypot(float(b), float(c))
    phase_deg = math.degrees(math.atan2(float(b), float(c)))
    return amp, phase_deg


def _wrap_deg(phase):
    while phase > 180.0:
        phase -= 360.0
    while phase < -180.0:
        phase += 360.0
    return phase


def _dump_current_scope(motor, timeout_s=4.0, abort_event=None):
    """Wait for firmware current-step/sine DONE, then collect debug PDO 5."""
    n = 1024
    fs = 25000.0
    got = {}
    deadline = time.time() + timeout_s
    state = 0
    while time.time() < deadline:
        if abort_event is not None and abort_event.is_set():
            return None, None, None, None
        dbg = motor.get_debug_values()
        if not dbg or len(dbg) < 16:
            time.sleep(0.001)
            continue
        try:
            base = int(round(float(dbg[0])))
            n = max(1, int(round(float(dbg[1]))))
            fs = float(dbg[2]) or fs
            state = int(round(float(dbg[3])))
        except (TypeError, ValueError):
            time.sleep(0.001)
            continue
        if state >= 3:
            for k in range(4):
                i = base + k
                if 0 <= i < n and i not in got:
                    got[i] = (
                        float(dbg[4 + 3 * k]),
                        float(dbg[5 + 3 * k]),
                        float(dbg[6 + 3 * k]),
                    )
            if len(got) >= n:
                break
        time.sleep(0.001)
    if len(got) < 8:
        return None, None, None, None
    dt = 1.0 / fs if fs > 0 else 40e-6
    t, u, y = [], [], []
    for i in range(n):
        if i not in got:
            continue
        iref, i_d, _iq = got[i]
        t.append(i * dt)
        u.append(iref)
        y.append(i_d)
    return np.asarray(t), np.asarray(u), np.asarray(y), fs


class FrequencyResponseTest:
    """Closed-loop tracking frequency response T(jω) for position, speed or current."""

    _start_freq = float(os.environ.get("START_FREQ", 2.0))
    _stop_freq = float(os.environ.get("STOP_FREQ", 30.0))
    AMPLITUDE = float(os.environ.get("AMPLITUDE", 10))
    CYCLES_PER_FREQ = 6
    SAMPLE_INTERVAL = 0.001
    SETTLE_TIME = 0.25
    MIN_SAMPLES = 24
    NYQUIST_FRACTION = 0.35
    kind = "position"

    FREQUENCIES = np.logspace(
        np.log10(max(_start_freq, 0.2)),
        np.log10(max(_stop_freq, 1.0)),
        20,
    )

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
        self.results = []
        self.sample_rate_hz = None
        self.kind = "position"

    def setup(self) -> bool:
        print("\n" + "=" * 60)
        print("Closed-loop position frequency response")
        print("=" * 60)

        if self._external_motor:
            print("  Using existing motor connection")
            print(f"  Sine amplitude: {self.AMPLITUDE} deg")
            print(f"  Frequency range: {self.FREQUENCIES[0]:.2f} - {self.FREQUENCIES[-1]:.2f} Hz")
            return True

        try:
            self.motor = HDriveETC(adapter=self.adapter, slave_index=0, cycle_time_ms=0.2)
            print("  Connecting to motor...")
            self.motor.connect()
            time.sleep(0.5)

            print("  Setting motor to POSITION (CSP) mode")
            self.motor.set_mode(Mode.POSITION)
            self.motor.enable()
            bw_current = int(os.environ.get("BW_CURRENT", 1000))
            bw_speed = int(os.environ.get("BW_SPEED", 0))
            bw_position = int(os.environ.get("BW_POSITION", 30))
            self.motor.set_control_bandwidth(bw_current, bw_speed, bw_position)
            print(f"  Control bandwidth: current={bw_current} Hz, speed={bw_speed} Hz, position={bw_position} Hz")
            self.motor.set_damping(int(os.environ.get("MOTOR_DAMPING", 200)))
            self.motor.set_rotor_inertia(int(os.environ.get("ROTOR_INERTIA", 800)))
            torque_limit = int(os.environ.get("TORQUE_LIMIT", 300))
            self.motor.write_sdo(0x6072, 0x00, torque_limit)
            self.motor.trigger_parameter_calculation()
            time.sleep(0.5)
            self.motor.hold_current_position()

            initial_pos = self.motor.get_position()
            print(f"  Initial position: {initial_pos:.1f} deg")
            print(f"  Sine amplitude: {self.AMPLITUDE} deg")
            print(f"  Frequency range: {self.FREQUENCIES[0]:.2f} - {self.FREQUENCIES[-1]:.2f} Hz")
            print("  [OK] Motor ready in CSP")
            return True

        except Exception as e:
            print(f"  [ERROR] Setup failed: {e}")
            return False

    def teardown(self):
        if self.motor and not self._external_motor:
            try:
                print("\n  Stopping motor...")
                self.motor.set_mode(Mode.STOP)
                time.sleep(0.5)
                self.motor.disconnect()
                print("  [OK] Motor connection closed")
            except Exception as e:
                print(f"  [ERROR] Teardown error: {e}")

    def test_frequency(self, frequency, center):
        period = 1.0 / frequency
        duration = self.CYCLES_PER_FREQ * period + self.SETTLE_TIME
        duration = max(duration, self.SETTLE_TIME + 3.0 * period)

        print(f"\n  Testing {frequency:.2f} Hz (dur: {duration:.2f}s)...", end=" ", flush=True)

        amp = float(self.AMPLITUDE)
        omega = 2.0 * math.pi * frequency
        times = []
        commanded = []
        actual = []
        vel_mode = self.kind == "velocity"

        t0 = time.perf_counter()
        while True:
            if getattr(self, "abort_event", None) and self.abort_event.is_set():
                break
            t = time.perf_counter() - t0
            if t >= duration:
                break
            ac = amp * math.sin(omega * t)
            if vel_mode:
                cmd = ac
                self.motor.set_velocity(int(round(cmd)))
                rpm = float(self.motor.get_velocity() or 0)
                act = rpm * 6.0
            else:
                cmd = center + ac
                self.motor.set_position(cmd)
                act = self.motor.get_position()
                if act is None:
                    act = center
            times.append(t)
            commanded.append(float(cmd))
            actual.append(float(act))
            time.sleep(self.SAMPLE_INTERVAL)

        if vel_mode:
            self.motor.set_velocity(0)
        else:
            self.motor.set_position(center)

        return self._fit_tone(frequency, times, commanded, actual)

    def test_frequency_current(self, frequency):
        from hdrive_etc.protocol import WEBUI_DEBUG_OUTPUTS

        print(f"\n  Testing {frequency:.2f} Hz (firmware Id sine)...", end=" ", flush=True)
        amp = int(round(float(self.AMPLITUDE)))
        freq_cHz = int(round(float(frequency) * 100.0))
        if freq_cHz < 1:
            freq_cHz = 1
        prev = list(getattr(self.motor, "_target_debug_outputs", None) or WEBUI_DEBUG_OUTPUTS)
        try:
            self.motor.set_mode(Mode.STOP)
            self.motor.set_controlword(0x0006)
            time.sleep(0.04)
            self.motor.set_torque(amp)
            dump = [5, 0, freq_cHz, 0, 0, 0, 0, 0]
            if len(prev) == 8:
                dump[6], dump[7] = prev[6], prev[7]
            self.motor.set_debug_outputs(dump)
            time.sleep(0.02)
            self.motor.set_mode(Mode.CURRENT_STEP)
            self.motor.clear_controlword()
            time.sleep(0.15)
            stride_est = max(1, int(round(25000.0 / (128.0 * max(frequency, 0.5)))))
            timeout = 2.5 + 1024.0 * min(stride_est, 250) / 25000.0
            t, u, y, fs = _dump_current_scope(
                self.motor, timeout_s=timeout, abort_event=getattr(self, "abort_event", None)
            )
        finally:
            self.motor.set_debug_outputs(prev)
            self.motor.set_mode(Mode.STOP)
            self.motor.set_controlword(0x0006)
            self.motor.set_torque(0)

        if t is None:
            print("SKIP: no firmware capture (needs mode −15 sine / debug PDO 5)")
            return None
        self.sample_rate_hz = fs
        return self._fit_tone(frequency, t, u, y, check_nyquist=False)

    def _fit_tone(self, frequency, times, commanded, actual, check_nyquist=True):
        t = np.asarray(times, dtype=float)
        u = np.asarray(commanded, dtype=float)
        y = np.asarray(actual, dtype=float)
        if t.size < self.MIN_SAMPLES:
            print(f"SKIP: only {t.size} samples")
            return None

        dt = np.median(np.diff(t)) if t.size > 1 else 0.0
        fs = (1.0 / dt) if dt > 1e-6 else 0.0
        self.sample_rate_hz = fs
        if check_nyquist and fs > 0 and frequency > self.NYQUIST_FRACTION * fs:
            print(f"SKIP: {frequency:.1f} Hz > {self.NYQUIST_FRACTION:.2f}×{fs:.0f} Hz sample rate")
            return None

        settle = self.SETTLE_TIME
        if self.kind == "current":
            settle = 0.0 if t.size == 0 else float(t[min(t.size // 8, t.size - 1)])
        mask = t >= settle
        if int(np.count_nonzero(mask)) < self.MIN_SAMPLES:
            mask = np.ones(t.size, dtype=bool)

        t_w, u_w, y_w = t[mask], u[mask], y[mask]
        u_amp, u_ph = _fit_sine(t_w, u_w, frequency)
        y_amp, y_ph = _fit_sine(t_w, y_w, frequency)

        if u_amp < 1e-6:
            print("SKIP: commanded sine amplitude ~0")
            return None

        gain_lin = y_amp / u_amp
        gain_db = 20.0 * math.log10(gain_lin) if gain_lin > 0 else -100.0
        phase_deg = _wrap_deg(y_ph - u_ph)

        print(f"Gain: {gain_db:+6.2f} dB, Phase: {phase_deg:+7.1f}°  ({fs:.0f} Hz cap)")

        return {
            "frequency": float(frequency),
            "gain_db": float(gain_db),
            "phase_deg": float(phase_deg),
            "sample_rate_hz": float(fs),
            "timestamps": t,
            "target": u,
            "actual": y,
        }

    def run_frequency_sweep(self):
        kind = self.kind or "position"
        labels = {
            "position": "closed-loop T = θ_act / θ_cmd",
            "velocity": "closed-loop T = ω_act / ω_cmd",
            "current": "closed-loop T = Id / Id_ref",
        }
        print("\n" + "-" * 60)
        print(f"Running Frequency Sweep ({labels.get(kind, kind)})")
        print("-" * 60)
        print(f"Frequencies: {len(self.FREQUENCIES)}")
        print(f"Amplitude: {self.AMPLITUDE}")
        print(f"Cycles per frequency: {self.CYCLES_PER_FREQ}")

        center = 0.0
        if kind == "position":
            center_pos = self.motor.hold_current_position()
            center = 0.0 if center_pos is None else float(center_pos)
        elif kind == "velocity":
            self.motor.set_velocity(0)
            self.motor.set_mode(Mode.VELOCITY)
            self.motor.clear_controlword()
            time.sleep(0.12)

        self.results = []
        for freq in self.FREQUENCIES:
            if getattr(self, "abort_event", None) and self.abort_event.is_set():
                print("\n  [ABORT] Test aborted by user")
                return
            if kind == "current":
                result = self.test_frequency_current(float(freq))
            else:
                result = self.test_frequency(float(freq), center)
            if result is not None:
                self.results.append(result)

        if kind == "position":
            self.motor.set_position(center)
        elif kind == "velocity":
            self.motor.set_velocity(0)
        print(f"\n  [OK] Completed {len(self.results)} frequency tests")

    def analyze_results(self):
        print("\n" + "-" * 60)
        print("Closed-loop frequency response")
        print("-" * 60)

        frequencies = [r["frequency"] for r in self.results]
        gains_db = [r["gain_db"] for r in self.results]
        phases_deg = [r["phase_deg"] for r in self.results]

        unwrapped = np.rad2deg(np.unwrap(np.deg2rad(np.asarray(phases_deg, dtype=float))))
        for i, r in enumerate(self.results):
            r["phase_deg"] = float(unwrapped[i])
        phases_deg = [r["phase_deg"] for r in self.results]

        gains_array = np.array(gains_db, dtype=float)
        dc_gain = float(gains_db[0])
        cutoff_gain = dc_gain - 3.0

        bandwidth_idx = np.where(gains_array < cutoff_gain)[0]
        if len(bandwidth_idx) > 0:
            idx = int(bandwidth_idx[0])
            if idx > 0:
                f1, g1 = frequencies[idx - 1], gains_db[idx - 1]
                f2, g2 = frequencies[idx], gains_db[idx]
                bandwidth = f1 + (cutoff_gain - g1) * (f2 - f1) / (g2 - g1)
            else:
                bandwidth = frequencies[0]
        else:
            bandwidth = frequencies[-1]

        peak_gain = float(np.max(gains_array))

        print(f"\nClosed-loop T(jω):")
        print(f"  DC Gain:          {dc_gain:+6.2f} dB")
        print(f"  Peak Gain:        {peak_gain:+6.2f} dB")
        print(f"  Bandwidth (-3dB): {bandwidth:6.2f} Hz")
        if self.sample_rate_hz:
            print(f"  Host sample rate: {self.sample_rate_hz:6.0f} Hz")

        return {
            "dc_gain": dc_gain,
            "bandwidth": float(bandwidth),
            "peak_gain": peak_gain,
            "phase_margin": None,
            "sample_rate_hz": self.sample_rate_hz,
        }

    def plot_bode(self, analysis: dict) -> str:
        print("\n" + "-" * 60)
        print("Generating Bode Plot")
        print("-" * 60)

        frequencies = [r["frequency"] for r in self.results]
        gains_db = [r["gain_db"] for r in self.results]
        phases_deg = [r["phase_deg"] for r in self.results]

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))
        fig.suptitle(
            {
                "velocity": f"Closed-loop speed T(jω) = ω_act / ω_cmd\nAmplitude: {self.AMPLITUDE} °/s",
                "current": f"Closed-loop current T(jω) = Id / Id_ref\nAmplitude: {self.AMPLITUDE} mA",
            }.get(self.kind, f"Closed-loop position T(jω) = θ_act / θ_cmd\nAmplitude: {self.AMPLITUDE} deg"),
            fontsize=14,
            fontweight="bold",
        )

        ax1.semilogx(frequencies, gains_db, "b-o", linewidth=2, markersize=6, label="Measured")
        ax1.axhline(
            analysis["dc_gain"] - 3,
            color="r",
            linestyle="--",
            linewidth=1,
            label=f'-3dB ({analysis["dc_gain"] - 3:.1f} dB)',
        )
        ax1.axvline(
            analysis["bandwidth"],
            color="g",
            linestyle="--",
            linewidth=1,
            label=f'Bandwidth: {analysis["bandwidth"]:.1f} Hz',
        )
        ax1.axhline(0, color="k", linestyle="-", linewidth=0.5, alpha=0.5)
        ax1.set_ylabel("Magnitude (dB)", fontsize=11)
        ax1.set_title(
            f'Magnitude (DC {analysis["dc_gain"]:.1f} dB, BW {analysis["bandwidth"]:.1f} Hz)',
            fontsize=12,
        )
        ax1.grid(True, which="both", alpha=0.3)
        ax1.legend(loc="upper right")
        ax1.set_xlim(frequencies[0], frequencies[-1])

        ax2.semilogx(frequencies, phases_deg, "r-o", linewidth=2, markersize=6, label="Measured")
        ax2.axhline(0, color="k", linestyle="-", linewidth=0.5, alpha=0.5)
        ax2.set_xlabel("Frequency (Hz)", fontsize=11)
        ax2.set_ylabel("Phase (deg)", fontsize=11)
        ax2.set_title("Phase (relative to commanded sine)", fontsize=12)
        ax2.grid(True, which="both", alpha=0.3)
        ax2.legend(loc="lower left")
        ax2.set_xlim(frequencies[0], frequencies[-1])

        plt.tight_layout()

        if self.output_file:
            filepath = Path(self.output_file)
        else:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"frequency_response_test_{timestamp}.png"
            filepath = Path(__file__).parent / filename

        filepath.parent.mkdir(parents=True, exist_ok=True)
        plt.savefig(filepath, dpi=150, bbox_inches="tight")
        print(f"  [OK] Bode plot saved: {filepath.name}")
        plt.close()
        return str(filepath)

    def run_all_tests(self) -> bool:
        if not self.setup():
            return False

        try:
            self.run_frequency_sweep()
            if not self.results:
                print("\n[ERROR] No frequency data captured")
                return False
            analysis = self.analyze_results()
            plot_file = self.plot_bode(analysis)

            print("\n" + "=" * 60)
            print("Test Summary")
            print("=" * 60)
            print(f"  Frequencies tested: {len(self.results)}")
            print(f"  Amplitude:          {self.AMPLITUDE} deg")
            print(f"  Bandwidth:          {analysis['bandwidth']:.2f} Hz")
            print(f"  Bode plot saved:    {Path(plot_file).name}")
            print("=" * 60)
            print("\n[OK] Frequency response test completed successfully")
            return True

        except Exception as e:
            print(f"\n[ERROR] Test failed: {e}")
            import traceback
            traceback.print_exc()
            return False
        finally:
            self.teardown()


if __name__ == "__main__":
    adapter = os.environ.get("ADAPTER", None)
    output_file = os.environ.get("OUTPUT_FILE", None)
    tester = FrequencyResponseTest(adapter, output_file=output_file)
    success = tester.run_all_tests()
    sys.exit(0 if success else 1)
