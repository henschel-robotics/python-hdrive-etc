"""Name (CoE 0x66F4), type (0x1018:2, 0x1008) and hardware version / revision (0x66F5 / 0x66F6) in the drive's EEPROM."""

import time

DRIVE_NAME_OBJ = 0x66F4
DRIVE_NAME_LEN = 16
HW_VERSION_OBJ = 0x66F5  # STRING(8), the drive refuses writes once a value is stored
HW_REVISION_OBJ = 0x66F6
HW_REVISION_PINS_OBJ = 0x66F7  # USINT, board revision code from the strap pins, 0..15
HW_TEXT_LEN = 8
DRIVE_TYPES = {0: "HDrive17-ETC2", 1: "HDrive23-ETC2"}  # 0x1018:2; the type name is also the default drive name
TRIGGER_STORE_PARAMETERS = 2  # 0x6637: store the user parameters, reboot


def _check_text(text, max_len, label):
    value = str(text or "").strip()
    if len(value) > max_len:
        raise ValueError(f"{label} is too long (max. {max_len} characters)")
    if any(not 0x20 <= ord(c) <= 0x7E for c in value):
        raise ValueError("Use letters without umlauts or accents, digits and punctuation only")
    return value


def check_drive_name(text):
    """Trimmed name, or ValueError with a message for the user. Empty = default (type name)."""
    return _check_text(text, DRIVE_NAME_LEN, "Name")


def format_yyyymmdd(value):
    """20261222 -> '2026-12-22'; None for 0, missing or implausible values."""
    try:
        v = int(value)
    except (TypeError, ValueError):
        return None
    y, m, d = v // 10000, (v // 100) % 100, v % 100
    if not (2020 <= y <= 2099 and 1 <= m <= 12 and 1 <= d <= 31):
        return None
    return f"{y:04d}-{m:02d}-{d:02d}"


def _slave(motor):
    return motor._get_master().slaves[motor.slave_index]


def _read_text(motor, index):
    return bytes(_slave(motor).sdo_read(index, 0)).split(b"\x00", 1)[0].decode("ascii", errors="replace")


def _write_text(motor, index, text, size):
    _slave(motor).sdo_write(index, 0, text.encode("ascii").ljust(size, b"\x00"))


def read_drive_name(motor):
    """Name of one drive, the type name when the user gave none. Raises on firmware without 0x66F4."""
    return _read_text(motor, DRIVE_NAME_OBJ)


def read_hardware(motor):
    """(version, revision), "" = not set yet. Raises on firmware without the objects."""
    return _read_text(motor, HW_VERSION_OBJ), _read_text(motor, HW_REVISION_OBJ)


def read_revision_pins(motor):
    """Board revision code from the strap pins, 0..15. Raises on firmware without 0x66F7."""
    return int(motor.read_sdo(HW_REVISION_PINS_OBJ, 0, "B"))


def read_drive_type(motor):
    """0x1018:2 of one drive: 0 = HDrive17-ETC2, 1 = HDrive23-ETC2."""
    return int(motor.read_sdo(0x1018, 2, "I"))


UNSAVED = {"error": "The drive has unsaved parameters. Save them on Settings > Motor, or restart the drive first."}


def _saved(motor):
    return int(motor.read_sdo(0x66F1, 3, "B")) == 1


def _store_and_wait(motor, done):
    """0x6637 = 2, then wait for the reboot until *done()* and the parameter CRC are right."""
    try:
        motor.write_sdo(0x6637, 0, TRIGGER_STORE_PARAMETERS, data_type="B")
    except Exception:
        pass  # the drive may reset before it answers
    time.sleep(4.0)
    deadline = time.monotonic() + 12.0
    while time.monotonic() < deadline:
        try:
            if done() and _saved(motor):
                return True
        except Exception:
            pass
        time.sleep(0.5)
    return False


def store_drive_name(motor, text):
    """Write the name, store it (the drive reboots) and read it back. Blocks until the drive is back."""
    try:
        name = check_drive_name(text)
    except ValueError as exc:
        return {"error": str(exc)}
    try:
        old = read_drive_name(motor)
    except Exception:
        return {"error": "This firmware has no drive name (0x66F4)"}
    shown = name or DRIVE_TYPES.get(read_drive_type(motor), "")
    if old == shown:
        return {"ok": True, "name": shown, "note": "Name is already stored"}
    # The store takes the whole parameter record: do not save RAM test values along with the name.
    if not _saved(motor):
        return UNSAVED
    motor.stop()
    _write_text(motor, DRIVE_NAME_OBJ, name, DRIVE_NAME_LEN)
    if _store_and_wait(motor, lambda: read_drive_name(motor) == shown):
        return {"ok": True, "name": shown, "note": "Name stored"}
    return {"error": "Name not confirmed after the restart, please check"}
