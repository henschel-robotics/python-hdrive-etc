# HDrive EtherCAT Python SDK

Control [Henschel Robotics](https://henschel-robotics.ch) **HDrive** servo motors over **EtherCAT** from Python. No PLC required.

Works with both drive generations: **HDrive17/23-ETC2** (STM32) and **HDrive17/23-ETC** (Infineon). The generation is detected by itself.

![HDrive Web GUI](https://raw.githubusercontent.com/henschel-robotics/python-hdrive-etc/main/docs/images/01-home-dashboard.png)

## Web Interface

The SDK includes a full-featured **browser-based GUI** for motor control, monitoring, and testing.

```bash
pip install hdrive-etc
sudo "$(command -v hdrive-web)"     # Linux / Raspberry Pi
hdrive-web                          # Windows with Npcap
```

Then open **http://localhost:8081** in your browser. Raw EtherCAT frames need root rights on Linux.

![HDrive Web GUI — Dashboard](https://raw.githubusercontent.com/henschel-robotics/python-hdrive-etc/main/docs/images/01-home-dashboard.png)

The web GUI provides:

- **Real-time telemetry** — live position, velocity, torque, temperature, and supply voltage
- **Motor control** — switch modes (torque / velocity / position), set targets, enable / disable
- **Parameter tuning** — adjust control bandwidth, damping, and inertia
- **SDO browser** — read and write any drive object
- **Bus discovery** — scan the EtherCAT bus and configure PDO mapping
- **Built-in tests** — step response, Bode plot (frequency response), inertia identification, and network latency
- **Calibration** — start the calibrations of the drive from the browser
- **Firmware update** — File-over-EtherCAT (FoE) from **Service → Maintenance**

### Which drive has which page

| Page | HDrive17/23-ETC2 | HDrive17/23-ETC (Infineon) |
|---|---|---|
| Dashboard, Torque, Speed, Position, Sequencer | yes | yes |
| Homing to a limit switch | yes | yes, firmware 2.2.0 or newer |
| Homing to a hard stop | yes | – |
| Motor, Control Loop | yes | yes, without feedforward and notch filters |
| Calibration | R/L, encoder, torque ripple, autotuning | one run (−99) for everything |
| Step Response, Bode Plot, Inertia | yes | yes, without the current loop |
| EtherCAT Config, CoE Dictionary, Network Test | yes | yes, with its own object list |
| Maintenance, firmware update, configuration backup | yes | yes, without the check of the stored values |
| ISR Timing | yes | – |

What a drive does not have is hidden in the menu and refused by the server. Infineon drives should have firmware **2.2.1** or newer: older versions use another unit for some speeds, and before 2.2.0 there is no homing.

| Control | Step Response | EtherCAT Config |
|---|---|---|
| ![Control](https://raw.githubusercontent.com/henschel-robotics/python-hdrive-etc/main/docs/images/02-control-torque.png) | ![Step Response](https://raw.githubusercontent.com/henschel-robotics/python-hdrive-etc/main/docs/images/05-tuning-step-response.png) | ![EtherCAT](https://raw.githubusercontent.com/henschel-robotics/python-hdrive-etc/main/docs/images/11-ethercat-config.png) |

> **Full guide with all screenshots:** [`docs/web-interface.md`](docs/web-interface.md)

```
hdrive-web --adapter "\Device\NPF_{...}" --slave 0 --port 8081
hdrive-web --list-adapters
```

> The web GUI saves its configuration (adapter, slave, PDO mapping) to `~/.hdrive-etc/ethercat_config.json` (with `sudo`: `/root/.hdrive-etc/`). The path is shown at the start. To keep the file next to your script:
>
> ```bash
> hdrive-web --pdo-config ./ethercat_config.json
> ```

## Features

- **Simple API** — `motor.set_torque(200)` and you're done
- **Web interface** — built-in browser GUI for control, tuning, and testing
- **Real-time EtherCAT** — cyclic process data via PySOEM, cycle time selectable
- **CiA 402 state machine** — automatic enable/disable transitions
- **Thread-safe** — send commands from any thread
- **Context manager** — automatic connect/disconnect with `with` statement
- **SDO read/write** — read and write drive configuration objects
- **Auto-recovery** — background thread monitors slave health

## Installation

```bash
pip install hdrive-etc
```

Or install from source:

```bash
git clone https://github.com/henschel-robotics/python-hdrive-etc.git
cd python-hdrive-etc
pip install .
```

For development (editable install):

```bash
pip install -e ".[dev]"
```

## Quickstart

### 1. Configure the bus (one-time setup)

Start the web interface with a configuration file next to your script:

```bash
sudo "$(command -v hdrive-web)" --pdo-config ./ethercat_config.json
```

Open **http://localhost:8081**, go to **Fieldbus → EtherCAT Config**, select the adapter, click **Scan Bus**, then **Connect**. This writes `ethercat_config.json` with your adapter and the process data of the drives. Close the web interface before you start your script: only one program can use the bus.

### 2. Use the motor in your script

```python
from hdrive_etc import HDriveETC, Mode
import time

# slave_index = position of the HDrive on the bus (check "Scan Bus" in the web GUI)
with HDriveETC(slave_index=0, pdo_config_path="ethercat_config.json") as motor:
    motor.set_mode(Mode.TORQUE)  # the first mode also switches the motor on
    motor.set_torque(200)  # 200 mNm, the shaft accelerates without load

    time.sleep(1)
    print(f"Position: {motor.get_position():.1f} deg")
    print(f"Velocity: {motor.get_velocity():.1f} RPM")

    motor.stop()

# Motor is automatically stopped and disconnected when leaving the 'with' block
```

## API Reference

### Connect

```python
from hdrive_etc import HDriveETC

# Recommended: use ethercat_config.json from the web interface
with HDriveETC(slave_index=0, pdo_config_path="ethercat_config.json") as motor:
    motor.set_torque(200)

# Motor is stopped and connection is closed automatically.

# Alternative: specify adapter directly (slave_index is always required)
with HDriveETC(adapter=r"\Device\NPF_{...}", slave_index=0) as motor:
    motor.set_torque(200)
```

### Torque Control

```python
from hdrive_etc import Mode

# Set torque in milli-Newton-metres
motor.set_mode(Mode.TORQUE)
motor.set_torque(200)   # 200 mNm
```

### Velocity Control

```python
# Set velocity in deg/s (360 = 60 RPM)
motor.set_mode(Mode.VELOCITY)
motor.set_velocity(360)
```

### Position Control

```python
# Set target position in degrees. Without a path planner the motor goes there at full speed:
motor.set_mode(Mode.POSITION)
motor.set_position(90)

# With the path planner of the drive (speed in deg/s):
motor.set_velocity(720)
motor.set_mode(Mode.PROFILE_POSITION)
motor.set_position(360)
```

### Stop

```python
# Stop the motor (sets mode to 0 and switches it off)
motor.stop()
motor.set_mode(Mode.TORQUE)   # switches it on again
```

### Read / Write SDO Objects

```python
# Read a drive object (e.g. modes of operation display)
value = motor.read_sdo(0x6061, 0x00, 'b')
print(f"Current mode: {value}")

# Write a drive object
motor.write_sdo(0x6640, 0x01, 100)  # Set torque bandwidth
```

### Telemetry

```python
# Get motor status snapshot
status = motor.get_status()
print(f"Position: {status['position']}")
print(f"Velocity: {status['velocity']}")
print(f"Torque:   {status['torque']}")

# Individual readings
pos = motor.get_position()        # degrees
vel = motor.get_velocity()        # RPM
torque = motor.get_torque()       # mNm
state = motor.get_state_name()    # CiA 402 state name

# Communication health
stats = motor.get_comm_stats()
print(f"Success rate: {stats['success_rate']:.1f}%")
print(f"Cycle time:   {stats['cycle_time_actual_ms']:.2f} ms")
```

### Error Handling

```python
# Read error code from drive
error_code = motor.get_error_code()
print(motor.get_error_message(error_code))

# Clear manufacturer error register only (SDO 0x6637 = 100)
motor.clear_error()

# Recommended: SDO clear + CiA 402 fault reset on PDO (0x0080) then
# shutdown 0x0006 → switch on 0x0007 → enable 0x000F, matching firmware
# ``statemachine.h`` / ``Statemachine.cpp``.
motor.reset_motor_error()
```

### Firmware update (FoE)

In the browser: connect the drive, open **Service → Maintenance → Firmware Update**, drop the `.efw`
file and click **Update firmware**. The motor settings in the EEPROM are kept, and the drive restarts.
A file for the other drive generation is refused.

The same from Python:

```python
from hdrive_etc import HDriveETC

with open("firmware.efw", "rb") as f:
    image = f.read()

HDriveETC.update_firmware_foe(adapter=r"\Device\NPF_{...}", data=image,
                              filename="firmware.efw", slave_index=0)
```

The Python call does not check the generation: use only files made for your drive.

CiA 402 controlword constants (same names as firmware) are exported as
``CIA402_CW_FAULT_RESET``, ``CIA402_CW_SHUTDOWN``, ``CIA402_CW_SWITCH_ON``,
``CIA402_CW_ENABLE_OPERATION``.

### Control Tuning

```python
# Configure control parameters
motor.configure_control_parameters(
    rotor_inertia=1000,
    damping=500,
    torque_bw=100,
    velocity_bw=200,
    position_bw=300,
)
```

## Control Modes

| Constant              | Value | Description                          |
| --------------------- | ----- | ------------------------------------ |
| `Mode.TORQUE`         | 4     | Cyclic synchronous torque (CST)      |
| `Mode.VELOCITY`       | 2     | Cyclic synchronous velocity (CSV)    |
| `Mode.STEPPER`        | -3    | Stepper mode, open loop              |
| `Mode.POSITION`       | 8     | Cyclic synchronous position (CSP)    |
| `Mode.PROFILE_POSITION` | 1  | Profile position mode                |
| `Mode.PROFILE_VELOCITY` | 3  | Profile velocity mode                |
| `Mode.CALIBRATION`    | -99   | Manufacturer calibration mode        |
| `Mode.STOP`           | 0     | Motor disabled                       |

## CiA 402 States

After the connect the motor stays off. The first `set_mode()` (or the first one after `stop()`) leads it through these states. After a fault or a lost connection call `motor.enable()`:

| State                  | Description                     |
| ---------------------- | ------------------------------- |
| `not_ready`            | Drive is initializing           |
| `switch_on_disabled`   | Drive is disabled               |
| `ready_to_switch_on`   | Drive is ready                  |
| `switched_on`          | Drive is powered                |
| `operation_enabled`    | Drive accepts motion commands   |
| `fault`                | Drive is in fault state         |

## Examples

See the [`examples/`](examples/) folder:

- **`basic_control.py`** — Connect, apply torque, print telemetry
- **`velocity_mode.py`** — Constant speed control with direction reversal
- **`torque_mode.py`** — Torque ramp up/down
- **`position_mode.py`** — Move to a sequence of positions
- **`read_sdo.py`** — Read configuration objects via SDO

## Requirements

- Python 3.10+
- [PySOEM](https://github.com/bnjmnp/pysoem) >= 1.1.0
- [Npcap](https://npcap.com/) or WinPcap (Windows only)
  - **Important:** During Npcap installation, check **"Install Npcap in WinPcap API-compatible Mode"**
- EtherCAT-compatible network adapter
- HDrive servo motor with EtherCAT interface
- For USB-to-Ethernet adapters, use one based on the **ASIX AX88772** chipset (recommended for reliable real-time EtherCAT communication) e.g. TU2-ET100

## License

MIT — see [LICENSE](LICENSE) for details.

**Third-party notice:** This package depends on [PySOEM](https://github.com/bnjmnp/pysoem) (MIT),
which wraps [SOEM](https://github.com/OpenEtherCATsociety/SOEM) (GPLv3 / Commercial).
Users are responsible for complying with SOEM's license terms.
For commercial use of SOEM, contact [RT-Labs](https://rt-labs.com) (sales@rt-labs.com).

## Support

- **Email:** info@henschel-robotics.ch
- **Web:** https://henschel-robotics.ch
