"""Keeps the per-slave PDO entries of ``ethercat_config.json`` in step with the scanned bus."""

from __future__ import annotations

import json
from pathlib import Path

# Process data of other slaves on the bus: product code -> (rx, tx). Slaves that are not
# listed keep their own assignment.
KNOWN_PDOS = {}

# HDrive-only PDO numbers: a non-HDrive entry naming one of these is stale.
_HDRIVE_PDOS = {0x1605, 0x1A05, 0x1A06}


def _hex_list(pdos):
    return [f"0x{p:04X}" for p in pdos]


def _parse_pdo(value) -> int:
    if isinstance(value, str):
        return int(value, 16) if value.lower().startswith("0x") else int(value)
    return int(value)


def _is_hdrive(name: str) -> bool:
    return "hdrive" in (name or "").lower()


def _offered_pdos(slave) -> dict | None:
    """Process data for a drive nobody has configured yet: the standard set and what the GUI shows, as far as the firmware has it."""
    entry = {}
    for key, want in (("rx_pdo", (0x1600, 0x1605)), ("tx_pdo", (0x1A00, 0x1A06, 0x1A05))):
        offered = {_parse_pdo(p["pdo_index"]) for p in slave.get("available_" + key) or [] if not p.get("readonly")}
        entry[key] = _hex_list(p for p in want if p in offered)
    return entry if entry["rx_pdo"] and entry["tx_pdo"] else None


def sync_pdo_topology(cfg_path: str | None, found: list) -> bool:
    """Match the per-slave PDO entries in *cfg_path* to the scanned bus.

    *found* is :meth:`EtherCATBus.discover` output. A non-HDrive slave gets the
    PDOs of :data:`KNOWN_PDOS` (empty lists for unknown devices, which
    leaves their own assignment alone) when its entry is missing or carries
    HDrive PDOs. An HDrive whose entry is missing or empty gets ``default``, or
    without one the process data that the GUI needs.
    Returns True when the file was rewritten.
    """
    if not cfg_path or not found:
        return False
    path = Path(cfg_path)
    try:
        raw = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    except Exception as exc:
        print(f"[BUS] cannot read {cfg_path}: {exc}")
        return False
    slaves = raw.setdefault("slaves", {})
    default = raw.get("default") or {}
    changed = []
    for slave in found:
        key = str(int(slave["index"]))
        name = str(slave.get("device_name") or slave.get("name") or "")
        entry = slaves.get(key)
        rx = [_parse_pdo(p) for p in (entry or {}).get("rx_pdo", [])]
        tx = [_parse_pdo(p) for p in (entry or {}).get("tx_pdo", [])]
        if _is_hdrive(name):
            if entry is None or not (rx or tx):
                own = default or _offered_pdos(slave)
                if own:
                    slaves[key] = {**(entry or {}), "rx_pdo": list(own.get("rx_pdo", [])), "tx_pdo": list(own.get("tx_pdo", []))}
                    changed.append(f"{key}={name}(HDrive default)")
            continue
        try:
            product = _parse_pdo(slave.get("product_code") or 0)
        except ValueError:
            product = 0
        want_rx, want_tx = KNOWN_PDOS.get(product, ([], []))
        stale = entry is None or bool(_HDRIVE_PDOS & set(rx + tx) - set(want_rx + want_tx))
        if not stale and default:
            stale = rx == [_parse_pdo(p) for p in default.get("rx_pdo", [])] and tx == [_parse_pdo(p) for p in default.get("tx_pdo", [])]
        # A known slave left with empty lists keeps whatever assignment it holds, also a broken one.
        if not stale and not (rx or tx) and (want_rx or want_tx):
            stale = True
        if not stale:
            continue
        slaves[key] = {**(entry or {}), "rx_pdo": _hex_list(want_rx), "tx_pdo": _hex_list(want_tx)}
        changed.append(f"{key}={name}")
    if not changed:
        return False
    try:
        path.write_text(json.dumps(raw, indent=2) + "\n", encoding="utf-8")
    except Exception as exc:
        print(f"[BUS] cannot write {cfg_path}: {exc}")
        return False
    print(f"[BUS] PDO config matched to bus: {', '.join(changed)}")
    return True
