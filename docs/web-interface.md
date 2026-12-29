# HDrive ETC — Web Interface Guide

The HDrive ETC web interface provides full motor control, monitoring, tuning, and testing from any browser.

```bash
pip install hdrive-etc
sudo "$(command -v hdrive-web)"     # Linux / Raspberry Pi
hdrive-web                          # Windows with Npcap
```

Open **http://localhost:8081** in your browser. On the first start go to **Fieldbus → EtherCAT Config** (chapter 6) and connect the drive.

---

## 1. Home — Dashboard

![Dashboard](images/01-home-dashboard.png)

The home screen gives an at-a-glance overview of the motor:

- **Position** — current shaft angle in degrees (numeric display)
- **Speed** — rotor velocity in deg/s (gauge arc; 360 °/s = 60 RPM)
- **Torque** — actual torque in mNm (gauge arc)
- **Vs / Vp** — supply of the logic and of the motor in V
- **Temperature** — temperature of the electronics in °C
- **Thermal Derating** — how much the drive is derated due to temperature
- **Error 0x603F** — current error code with description, and the list of all codes
- **Digital Inputs** — LED indicators for IN 1 / IN 2

The status badge in the top-right shows **IDLE**, **ACTIVE**, or **ERROR** depending on the motor state.

The live sidebar on the right streams position, velocity, torque, demanded values, and CiA 402 state machine status in real time.

---

## 2. Motor Control

![Control — Torque / Speed](images/02-control-torque.png)

Navigate to **Control → Torque / Speed / Position** to command the motor. Each mode provides:

- A **target input** field (torque in mNm, velocity in deg/s, or position in degrees)
- A **live graph** showing commanded vs. actual values over time
- An **Emergency Stop** button that appears when the motor is active

### Position Mode

![Position Control](images/03-control-position.png)

In position mode you enter a target angle. The graph shows actual position tracking the setpoint.

### Sequencer

![Sequencer](images/04-control-sequencer.png)

The sequencer automates back-and-forth motion between two positions with configurable dwell time — useful for endurance testing and repeatability checks.

### Which pages you see

The menu follows the connected drive. **HDrive17-ETC2 / HDrive23-ETC2** drives have every page described here. On **HDrive17-ETC / HDrive23-ETC** drives (Infineon) these things are missing, because their firmware does not have them:

- hard-stop homing, torque mode with speed limit, jerk limit
- the separate calibrations R/L (−98), encoder (−99) and torque ripple (−97), and autotuning (−95). There is one page **Calibration (−99)** instead, see chapter 4
- step response and Bode plot of the current loop
- the check whether the stored values match the active ones, and the page ISR Timing

They should have firmware **2.2.1** or newer. The web GUI shows a message for older versions: these use another unit for some speeds, and before 2.2.0 there is no homing.

---

## 3. Measure

### Step Response

![Step Response](images/05-tuning-step-response.png)

**Measure → Step Response** applies a position or speed step (ETC2: also a current step) and records the transient response. After the test, the GUI displays:

- Rise time, settling time, overshoot, and steady-state error as metric cards
- A plot with target position (dashed), actual position (blue), and velocity (red)

Adjust **bandwidth**, **damping**, and **inertia** before running to iterate on tuning.

### Bode Plot (Frequency Response)

![Bode Plot](images/06-tuning-bode-plot.png)

**Measure → Bode Plot** commands a sinusoidal CSP position around the current shaft angle and plots the closed-loop tracking response \(T(j\omega)=\theta_\mathrm{act}/\theta_\mathrm{cmd}\). Use it to measure closed-loop bandwidth (−3 dB of \(T\)) and resonances. This is not an open-loop plant or loop-gain Bode plot.

### Inertia Identification

![Inertia Identification](images/07-tuning-inertia.png)

**Measure → Inertia** applies controlled torque pulses and calculates the load inertia from the resulting acceleration. The result can be written directly into the drive's inertia parameter.

### Network Latency Test

![Network Test](images/08-tuning-network-test.png)

**Fieldbus → Network Test** measures the SDO round-trip latency to the slave. Results include min, max, mean, median, P95, P99, and a histogram of the latency distribution. Useful for verifying cable quality and adapter performance.

---

## 4. Setup

### Motor Settings

![Motor Settings](images/09-settings-motor.png)

The **Setup** group:

- **Motor** — torque limit, motor values, digital I/O; ETC2 also the name of the drive
- **Control Loop** — bandwidths, damping, inertia and friction, the calculated gains, and saving to EEPROM
- **Calibration** (ETC2) — R/L (−98), Encoder (−99) and Torque ripple (−97); the motor rotates and must be free
- **Calibration → Autotuning (−95)** (ETC2) — the drive sets its position and speed controller itself, with the
  load mounted. The shaft turns about 120° forward and back, then it stands and hums, about 25 s. The
  drive stores the new values; if the run fails or is stopped, the old ones are kept. Needs a firmware
  with the object 0x6647
- **Calibration (−99)** (Infineon) — one run measures encoder, phase currents and torque ripple. The shaft must
  turn freely. The drive stores the result, restarts and is connected again by itself. If you stop the run
  half-way, switch the drive off and on: the stored values are active again

### Parameter field colours

| Appearance | Meaning |
|------------|---------|
| **Orange** text + orange left bar | Edited locally — not yet written to drive RAM |
| **Green** text + amber left bar + badge `not in EEPROM` | Accepted in drive RAM — not yet saved to EEPROM |
| Default styling | Matches the last committed EEPROM baseline |

Press **Enter** in a field (or use **Save → save to session**) to write RAM;
the field turns green. Persist with **Service → Maintenance → Save to EEPROM and restart**
(or **Save values to EEPROM** on the Motor and Control Loop pages).

---

## 5. Maintenance

![Maintenance](images/10-maintenance.png)

**Service → Maintenance** provides:

- **Firmware update (FoE)** — drop an `.efw` file and click **Update firmware**. The drive enters Bootstrap, the image is written over EtherCAT, then the motor reboots (~1 min). EEPROM configuration is kept. A file for the other drive generation is refused.
- **Configuration integrity** (ETC2, CoE `0x66F1`) — shows **Live CRC**, **NVM CRC**, and **Match**:
  - **Refresh CRC** — re-reads the object without saving.
  - **Save to EEPROM and restart** — intentional baseline: writes `0x6637 = 2` (EEPROM save + reboot). After reboot Match=yes and green “RAM-only” field markers clear. Record Live CRC afterwards to detect changes later.
  - Typical flow: edit (orange) → Enter / session save (green + amber bar, Match=no) → **Save to EEPROM and restart** → Match=yes.
- **Drive configuration** — saves the motor and control values to a file and writes them back. A file of the other drive generation is refused
- **Reset position to zero** — zeroes the position counter
- **Factory reset** — writes the factory values and restarts the drive
- **Firmware version** and drive identity information (CoE 0x100A)

---

## 6. EtherCAT Configuration

![EtherCAT Scan & PDO](images/11-ethercat-config.png)

The **EtherCAT Config** page handles bus setup:

1. **Select adapter** — pick the Ethernet interface connected to the EtherCAT bus
2. **Scan Bus** — detect all slaves; shows device name, vendor, product code, I/O sizes
3. **PDO Configuration** — check/uncheck RxPDO and TxPDO assignments per slave
4. **Save PDO Config** — persists the mapping to `ethercat_config.json` (in `~/.hdrive-etc/`, or the file given with `--pdo-config`); the system automatically disconnects, re-scans, and reconnects with the new mapping

### CoE Dictionary

**Fieldbus → CoE Dictionary** is a full-text searchable object dictionary. Filter by CiA 402 / manufacturer / communication / PDO, read any object via SDO, and write raw CoE units (for example 0x607A is 0.1°, not degrees).

---

## CLI Options

```
hdrive-web [OPTIONS]

  --adapter ADAPTER     Network adapter name (e.g. "\Device\NPF_{...}")
  --slave INDEX         Slave index (default: 0)
  --cycle MILLISECONDS  PDO cycle time in ms (default: 0.2)
  --port PORT           HTTP port (default: 8081)
  --pdo-config PATH     Path to ethercat_config.json
  --list-adapters       List available network adapters and exit
```
