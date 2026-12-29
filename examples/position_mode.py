"""
Position Control Example
~~~~~~~~~~~~~~~~~~~~~~~~

Move the motor to several target positions (degrees) with the path planner
of the drive (profile position mode).

Usage:
    python position_mode.py
"""

from hdrive_etc import HDriveETC, Mode
import time


def main():
    with HDriveETC(adapter="eth0", slave_index=0) as motor:
    # with HDriveETC(slave_index=0, pdo_config_path="ethercat_config.json") as motor:

        # Wait until motor is ready
        motor.set_velocity(720)  # deg/s
        motor.set_mode(Mode.PROFILE_POSITION)
        motor.enable()
        for _ in range(50):
            if motor.get_state_name() == "operation_enabled":
                break
            time.sleep(0.1)

        # Move to a sequence of positions
        targets = [90, 360, 0, -180, 0]

        for target in targets:
            print(f"Moving to {target} deg...")
            motor.set_position(target)

            # Wait until close to target (simple polling)
            for _ in range(100):
                pos = motor.get_position()
                error = abs(target - pos)
                print(f"  Target: {target:8.1f}  Actual: {pos:8.1f}  Error: {error:6.1f}")
                if error < 0.5:
                    print("  Reached target!")
                    break
                time.sleep(0.05)

            time.sleep(0.5)  # short pause between moves

        motor.stop()
        print("\nDone.")


if __name__ == "__main__":
    main()
