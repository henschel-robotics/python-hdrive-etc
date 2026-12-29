"""
Motor Step Response Test

Tests motor position control step response:
- Sends step position commands in position mode
- Captures demanded (target) and actual position over time
- Calculates position error and control metrics
- Analyzes settling time, overshoot, rise time
- Performs FFT analysis on step response
- Plots time-domain response and frequency spectrum
- Saves comprehensive analysis plots as PNG

Run as administrator: ADAPTER=\\Device\\NPF_{...} python test_step_response.py
"""

import os
import sys
import time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))
from hdrive_etc import HDriveETC, Mode

class StepResponseTest:
    """Test motor position control step response"""
    
    # Test configuration — overridable via environment variables
    STEP_SIZE = int(os.environ.get("STEP_SIZE", 10000))
    CAPTURE_DURATION = float(os.environ.get("CAPTURE_DURATION", 1.0))
    SAMPLE_INTERVAL = 0.001  # seconds - time between samples (1000 Hz)
    SETTLING_THRESHOLD = 50  # deg - position error threshold for settling
    
    def __init__(self, motor_or_adapter, output_file: str = None):
        """Initialize test with either an existing motor or an adapter name.
        
        Args:
            motor_or_adapter: Either an HDriveETC instance or an adapter name string.
            output_file: Path to save the plot image.
        """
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
        self.target_positions = []
        self.actual_positions = []
        self.position_errors = []
        self.velocities = []
        self.kind = "position"
        self.id_ref_mA = []
        self.id_mA = []
        self.iq_mA = []
        self.target_velocities = []
        self.actual_velocities = []
        self.sample_rate_hz = None
        
    def setup(self) -> bool:
        """Initialize motor connection (if not using external motor)"""
        print("\n" + "="*60)
        print("Motor Step Response Test")
        print("="*60)
        
        # Skip connection if using external motor
        if self._external_motor:
            print("  Using existing motor connection")
            print(f"  Step size: {self.STEP_SIZE} deg")
            return True
        
        try:
            self.motor = HDriveETC(adapter=self.adapter, slave_index=0, cycle_time_ms=0.02)
            print("  Connecting to motor...")
            self.motor.connect()
            time.sleep(0.5)
            
            # Hold actual position, then enable CSP (avoid a move to 0x607A = 0)
            print("  Setting motor to POSITION mode (hold current position)")
            self.motor.hold_current_position()
            self.motor.set_mode(Mode.POSITION)
            self.motor.enable()
            bw_current  = int(os.environ.get("BW_CURRENT", 800))
            bw_speed    = int(os.environ.get("BW_SPEED", 0))
            bw_position = int(os.environ.get("BW_POSITION", 20))
            self.motor.set_control_bandwidth(bw_current, bw_speed, bw_position)
            print(f"  Control bandwidth: current={bw_current} Hz, speed={bw_speed} Hz, position={bw_position} Hz")
            self.motor.set_damping(int(os.environ.get("MOTOR_DAMPING", 200)))
            self.motor.set_rotor_inertia(int(os.environ.get("ROTOR_INERTIA", 200)))
            self.motor.trigger_parameter_calculation()
            self.motor.hold_current_position()

            time.sleep(0.5)
            initial_pos = self.motor.hold_current_position()
            print(f"  Initial position: {initial_pos} deg")
            print(f"  Step size: {self.STEP_SIZE} deg")
            
            print("  [OK] Motor ready in POSITION mode")
            return True

        except Exception as e:
            print(f"  [ERROR] Setup failed: {e}")
            return False
    
    def teardown(self):
        """Clean up motor connection (only if we created it)"""
        if self.motor and not self._external_motor:
            try:
                print("\n  Stopping motor...")
                self.motor.set_mode(Mode.STOP)
                time.sleep(0.1)
                self.motor.disconnect()
                print("  [OK] Motor connection closed")
            except Exception as e:
                print(f"  [ERROR] Teardown error: {e}")
    
    def capture_step_response(self):
        """Capture step response data"""
        print("\n" + "-"*60)
        print(f"Capturing Step Response ({self.CAPTURE_DURATION}s)")
        print("-"*60)
        
        # Clear data arrays
        self.timestamps = []
        self.target_positions = []
        self.actual_positions = []
        self.position_errors = []
        
        # Step relative to the shaft angle now — never an absolute 0 / leftover 0x607A.
        initial_pos = self.motor.hold_current_position()
        target_pos = initial_pos + float(self.STEP_SIZE)

        print(f"  Initial: {initial_pos}")
        print(f"  Target:  {target_pos}")
        print(f"  Step:    {self.STEP_SIZE}")
        print()

        self._wait_operation_enabled()
        initial_pos = self.motor.hold_current_position()
        target_pos = initial_pos + float(self.STEP_SIZE)

        start_time = time.time()
        sample_count = 0
        step_sent = False
        # Short pre-trigger so the plot shows the step from rest, not a travel-in.
        pre_trigger_s = min(0.05, max(self.CAPTURE_DURATION * 0.1, 0.01))

        print("  Progress: ", end="", flush=True)
        last_progress = -1

        while (time.time() - start_time) < self.CAPTURE_DURATION:
            if getattr(self, 'abort_event', None) and self.abort_event.is_set():
                print("\n  [ABORT] Test aborted by user")
                return

            elapsed = time.time() - start_time

            if not step_sent and elapsed >= pre_trigger_s:
                self.motor.set_position(target_pos)
                step_sent = True

            commanded = target_pos if step_sent else initial_pos
            actual_pos = self.motor.get_position()
            error = target_pos - actual_pos

            self.timestamps.append(elapsed)
            self.target_positions.append(commanded)
            self.actual_positions.append(actual_pos)
            self.position_errors.append(error)
            self.velocities.append(self.motor.get_velocity())
            
            sample_count += 1
            
            # Update progress bar
            progress = int((elapsed / self.CAPTURE_DURATION) * 100)
            if progress != last_progress and progress % 10 == 0:
                print(f"{progress}% ", end="", flush=True)
                last_progress = progress
            
            # Wait for next sample
            time.sleep(self.SAMPLE_INTERVAL)
        
        print("100% [OK]")
        print(f"  Captured {sample_count} samples")
        print(f"  Sample rate: {sample_count / self.CAPTURE_DURATION:.1f} Hz")

    def capture_velocity_step(self):
        """CSV velocity step, sampled over EtherCAT (speed loop is slow enough)."""
        self.kind = "velocity"
        self.timestamps = []
        self.target_velocities = []
        self.actual_velocities = []
        self.velocities = []

        step = float(self.STEP_SIZE)
        self.motor.set_velocity(0)
        self.motor.set_mode(Mode.VELOCITY)
        self.motor.clear_controlword()
        self._wait_operation_enabled()
        time.sleep(0.05)

        pre_trigger_s = min(0.05, max(self.CAPTURE_DURATION * 0.1, 0.01))
        start_time = time.time()
        step_sent = False
        sample_count = 0

        while (time.time() - start_time) < self.CAPTURE_DURATION:
            if getattr(self, "abort_event", None) and self.abort_event.is_set():
                return
            elapsed = time.time() - start_time
            if not step_sent and elapsed >= pre_trigger_s:
                self.motor.set_velocity(int(round(step)))
                step_sent = True
            rpm = float(self.motor.get_velocity() or 0)
            actual_degs = rpm * 6.0
            commanded = step if step_sent else 0.0
            self.timestamps.append(elapsed)
            self.target_velocities.append(commanded)
            self.actual_velocities.append(actual_degs)
            self.velocities.append(actual_degs)
            sample_count += 1
            time.sleep(self.SAMPLE_INTERVAL)

        print(f"  Captured {sample_count} velocity samples")

    def capture_current_step(self):
        """Id step captured in firmware at PWM rate, dumped via debug PDO mode 5."""
        from hdrive_etc.protocol import WEBUI_DEBUG_OUTPUTS

        self.kind = "current"
        self.timestamps = []
        self.id_ref_mA = []
        self.id_mA = []
        self.iq_mA = []

        step_mA = int(round(float(self.STEP_SIZE)))
        self.motor.set_torque(step_mA)
        time.sleep(0.05)
        self.motor.set_mode(Mode.CURRENT_STEP)
        self.motor.clear_controlword()
        # Enable + pretrigger (128/25 kHz) + 1024 samples ≈ 45 ms, plus CiA ramp.
        time.sleep(0.20)

        prev = list(getattr(self.motor, "_target_debug_outputs", None) or WEBUI_DEBUG_OUTPUTS)
        got = {}
        n = 1024
        fs = 25000.0
        try:
            dump = [5, 0, 0, 0, 0, 0, 0, 0]
            if len(prev) == 8:
                dump[6], dump[7] = prev[6], prev[7]
            self.motor.set_debug_outputs(dump)
            deadline = time.time() + 2.5
            while time.time() < deadline and len(got) < n:
                if getattr(self, "abort_event", None) and self.abort_event.is_set():
                    return
                dbg = self.motor.get_debug_values()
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
            self.motor.set_debug_outputs(prev)

        if not got:
            return

        dt = 1.0 / fs if fs > 0 else 40e-6
        for i in range(n):
            if i not in got:
                continue
            iref, i_d, i_q = got[i]
            self.timestamps.append(i * dt)
            self.id_ref_mA.append(iref)
            self.id_mA.append(i_d)
            self.iq_mA.append(i_q)
        self.sample_rate_hz = fs
        print(f"  Captured {len(self.timestamps)} current samples at {fs:.0f} Hz")

    def _wait_operation_enabled(self, timeout_s=1.0):
        """Wait until CiA 402 Operation enabled so the PDO step is not ignored."""
        if not self.motor or not hasattr(self.motor, "get_state_name"):
            return
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if self.motor.get_state_name() == "operation_enabled":
                return
            if hasattr(self.motor, "hold_current_position"):
                try:
                    self.motor.hold_current_position()
                except Exception:
                    pass
            time.sleep(0.002)

    def analyze_generic(self, actual, target_end, unit_threshold):
        """Rise / settle / overshoot for a scalar step. *actual* and time share length."""
        if actual is None or len(actual) < 10:
            return None
        actual_array = np.array(actual, dtype=float)
        time_array = np.array(self.timestamps, dtype=float)
        initial = float(actual_array[0])
        target = float(target_end)
        step_size = target - initial
        error_array = target - actual_array

        pos_10 = initial + 0.1 * step_size
        pos_90 = initial + 0.9 * step_size
        if step_size >= 0:
            idx_10 = np.where(actual_array >= pos_10)[0]
            idx_90 = np.where(actual_array >= pos_90)[0]
            moved = np.where(actual_array >= initial + max(0.02 * abs(step_size), 1e-9))[0]
        else:
            idx_10 = np.where(actual_array <= pos_10)[0]
            idx_90 = np.where(actual_array <= pos_90)[0]
            moved = np.where(actual_array <= initial - max(0.02 * abs(step_size), 1e-9))[0]
        rise_time = None
        if len(idx_10) > 0 and len(idx_90) > 0:
            rise_time = float(time_array[idx_90[0]] - time_array[idx_10[0]])

        # Dead time before the shaft moves (CiA enable / PDO) must not enter settling.
        t0 = float(time_array[moved[0]]) if len(moved) else float(time_array[0])

        thresh = max(abs(unit_threshold), 0.02 * abs(step_size) if step_size != 0 else unit_threshold)
        settled_mask = np.abs(error_array) <= thresh
        settling_time = None
        dt = float(np.median(np.diff(time_array))) if len(time_array) > 2 else 0.001
        hold = max(3, int(round(0.008 / max(dt, 1e-6))))
        i0 = int(moved[0]) if len(moved) else 0
        if np.any(settled_mask):
            for i in range(i0, len(settled_mask) - hold):
                if np.all(settled_mask[i:i + hold]):
                    settling_time = float(time_array[i] - t0)
                    break

        if step_size >= 0:
            overshoot = float(np.max(actual_array) - target)
        else:
            overshoot = float(target - np.min(actual_array))
        overshoot_percent = (overshoot / abs(step_size) * 100) if step_size != 0 else 0.0

        return {
            "initial": initial,
            "target": target,
            "final": float(actual_array[-1]),
            "step_size": step_size,
            "rise_time": rise_time,
            "settling_time": settling_time,
            "overshoot": overshoot,
            "overshoot_percent": overshoot_percent,
            "steady_state_error": abs(float(error_array[-1])),
            "rms_error": float(np.sqrt(np.mean(error_array ** 2))),
            "sample_rate_hz": self.sample_rate_hz,
        }
    
    def analyze_step_response(self):
        """Analyze step response characteristics"""
        print("\n" + "-"*60)
        print("Step Response Analysis")
        print("-"*60)

        if not self.actual_positions or len(self.actual_positions) < 10:
            print("  [ERROR] Insufficient data")
            return None

        target = self.target_positions[-1]
        step = abs(float(target) - float(self.actual_positions[0]))
        return self.analyze_generic(self.actual_positions, target, max(0.5, 0.02 * step))

    def print_metrics(self, metrics: dict):
        """Print step response metrics"""
        if not metrics:
            return
        
        print(f"\nPosition:")
        print(f"  Initial:      {metrics['initial']:8.0f} deg")
        print(f"  Target:       {metrics['target']:8.0f} deg")
        print(f"  Final:        {metrics['final']:8.0f} deg")
        print(f"  Step Size:    {metrics['step_size']:8.0f} deg")
        
        print(f"\nTiming:")
        if metrics['rise_time'] is not None:
            print(f"  Rise Time (10-90%):  {metrics['rise_time']*1000:.1f} ms")
        else:
            print(f"  Rise Time (10-90%):  N/A (not reached 90%)")
        
        if metrics['settling_time'] is not None:
            print(f"  Settling Time (±{self.SETTLING_THRESHOLD}): {metrics['settling_time']*1000:.1f} ms")
        else:
            print(f"  Settling Time (±{self.SETTLING_THRESHOLD}): N/A (not settled)")
        
        print(f"\nError:")
        print(f"  Overshoot:           {metrics['overshoot']:8.0f} deg ({metrics['overshoot_percent']:.1f}%)")
        print(f"  Steady-State Error:  {metrics['steady_state_error']:8.0f} deg")
        print(f"  RMS Error:           {metrics['rms_error']:8.1f} deg")
       
    def plot_step_response(self, metrics: dict) -> str:
        """Plot step response with position and velocity (time domain)"""
        print("\n" + "-"*60)
        print("Generating Step Response Plots")
        print("-"*60)

        fig = plt.figure(figsize=(14, 8))
        gs = fig.add_gridspec(2, 1, hspace=0.3)

        ax1 = fig.add_subplot(gs[0])
        ax2 = fig.add_subplot(gs[1])

        fig.suptitle(
            f'Motor Step Response Test - Step: {self.STEP_SIZE} deg',
            fontsize=14,
            fontweight='bold'
        )

        # --- Plot 1: Position vs Time ---
        ax1.plot(
            self.timestamps,
            self.target_positions,
            'k--',
            linewidth=1.5,
            label='Target Position'
        )
        ax1.plot(
            self.timestamps,
            self.actual_positions,
            'b-',
            linewidth=1,
            label='Actual Position'
        )

        ax1.set_ylabel('Position (deg)')
        ax1.set_xlim(0, self.CAPTURE_DURATION)
        ax1.grid(True, alpha=0.3)
        ax1.legend(loc='right')

        # Settling band
        target = metrics['target']
        ax1.axhline(target + self.SETTLING_THRESHOLD, color='g', linestyle=':', alpha=0.5)
        ax1.axhline(target - self.SETTLING_THRESHOLD, color='g', linestyle=':', alpha=0.5)
        ax1.fill_between(
            self.timestamps,
            target - self.SETTLING_THRESHOLD,
            target + self.SETTLING_THRESHOLD,
            alpha=0.1,
            color='green'
        )

        if metrics['rise_time'] and metrics['settling_time']:
            ax1.set_title(
                f'Position Response (Rise: {metrics["rise_time"]*1000:.1f} ms, '
                f'Settling: {metrics["settling_time"]*1000:.1f} ms)'
            )
        else:
            ax1.set_title('Position Step Response')

        # --- Plot 2: Velocity vs Time ---
        ax2.plot(
            self.timestamps,
            self.velocities,
            'r-',
            linewidth=1,
            label='Velocity'
        )

        ax2.set_xlabel('Time (s)')
        ax2.set_ylabel('Velocity (deg/s)')
        ax2.set_xlim(0, self.CAPTURE_DURATION)
        ax2.grid(True, alpha=0.3)
        ax2.legend(loc='upper right')
        ax2.set_title('Velocity Response')

        # Save plot
        if self.output_file:
            filepath = Path(self.output_file)
        else:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"step_response_test_{timestamp}.png"
            filepath = Path(__file__).parent / filename

        filepath.parent.mkdir(parents=True, exist_ok=True)
        plt.savefig(filepath, dpi=150, bbox_inches='tight')
        plt.close()

        print(f"  [OK] Plot saved: {filepath.name}")
        return str(filepath)

    def run_all_tests(self) -> bool:
        """Run step response test"""
        if not self.setup():
            return False
        
        try:
            # Capture step response
            self.capture_step_response()
            
            # Check if we have valid data
            if len(self.actual_positions) == 0:
                print("\n[ERROR] No position data captured!")
                return False
            
            # Analyze step response
            metrics = self.analyze_step_response()
            
            # Print results
            self.print_metrics(metrics)
            
            # Plot response
            plot_file = self.plot_step_response(metrics)
            
            # Summary
            print("\n" + "="*60)
            print("Test Summary")
            print("="*60)
            print(f"  Duration:       {self.CAPTURE_DURATION}s")
            print(f"  Samples:        {len(self.actual_positions)}")
            print(f"  Step Size:      {self.STEP_SIZE} deg")
            print(f"  Plot saved:     {Path(plot_file).name}")
            print("="*60)
            print("\n[OK] Step response test completed successfully")
            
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
    tester = StepResponseTest(adapter, output_file=output_file)
    success = tester.run_all_tests()
    sys.exit(0 if success else 1)
