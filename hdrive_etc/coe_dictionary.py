"""CoE object dictionary catalog (from HDrive ESI) and SDO type codecs."""

from __future__ import annotations

import json
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

_DATA_DIR = Path(__file__).resolve().parent / "data"
_JSON_PATH = _DATA_DIR / "coe_dictionary.json"  # HDrive17/23-ETC2
_JSON_PATH_INFINEON = _DATA_DIR / "coe_dictionary_infineon.json"  # HDrive17/23-ETC

# IEC 61131 / EtherCAT type → (struct fmt, size bytes, signed-or-float)
_TYPE_CODEC = {
    "BOOL": ("B", 1, False),
    "BYTE": ("B", 1, False),
    "USINT": ("B", 1, False),
    "SINT": ("b", 1, True),
    "UINT": ("H", 2, False),
    "WORD": ("H", 2, False),
    "INT": ("h", 2, True),
    "UDINT": ("I", 4, False),
    "DWORD": ("I", 4, False),
    "DINT": ("i", 4, True),
    "ULINT": ("Q", 8, False),
    "LINT": ("q", 8, True),
    "REAL": ("f", 4, True),
}

_STRING_PREFIX = "STRING("


def _text(el, default=""):
    if el is None or el.text is None:
        return default
    return el.text.strip()


def _parse_index(raw):
    s = (raw or "").strip()
    if s.lower().startswith("#x"):
        return int(s[2:], 16)
    if s.lower().startswith("0x"):
        return int(s, 16)
    return int(s, 0) if s else 0


def _parse_subidx(raw):
    s = (raw or "").strip()
    if not s:
        return None
    if s.lower().startswith("#x"):
        return int(s[2:], 16)
    return int(s, 0)


def _group_for(index):
    if 0x1600 <= index <= 0x17FF or 0x1A00 <= index <= 0x1BFF:
        return "pdo"
    if 0x1000 <= index <= 0x1FFF or index >= 0xF000:
        return "communication"
    if 0x2000 <= index <= 0x5FFF or 0x6600 <= index <= 0x67FF:
        return "manufacturer"
    if 0x6000 <= index <= 0x9FFF:
        return "cia402"
    return "other"


def _codec_for(type_name):
    t = (type_name or "").strip().upper()
    if t.startswith(_STRING_PREFIX):
        try:
            n = int(t[len(_STRING_PREFIX) :].rstrip(")"))
        except ValueError:
            n = 0
        return {"kind": "string", "size": n, "fmt": None, "signed": False}
    spec = _TYPE_CODEC.get(t)
    if spec:
        fmt, size, signed = spec
        kind = "float" if fmt == "f" else "int"
        return {"kind": kind, "size": size, "fmt": fmt, "signed": signed}
    return {"kind": "raw", "size": 0, "fmt": None, "signed": False}


def parse_esi_dictionary(xml_path):
    """Return a flat list of CoE entries from an EtherCAT ESI file."""
    tree = ET.parse(xml_path)
    root = tree.getroot()
    dict_el = None
    for el in root.iter():
        if el.tag.endswith("Dictionary"):
            dict_el = el
            break
    if dict_el is None:
        raise ValueError("ESI has no Profile/Dictionary")

    datatypes = {}
    for dt in dict_el.iter():
        if not dt.tag.endswith("DataType"):
            continue
        name_el = None
        for child in list(dt):
            if child.tag.endswith("Name") and name_el is None:
                name_el = child
                break
        name = _text(name_el)
        if not name:
            continue
        subs = []
        for sub in list(dt):
            if not sub.tag.endswith("SubItem"):
                continue
            flags = None
            for ch in list(sub):
                if ch.tag.endswith("Flags"):
                    flags = ch
                    break
            access = "rw"
            if flags is not None:
                for ch in list(flags):
                    if ch.tag.endswith("Access"):
                        access = _text(ch, "rw").lower()
            subidx = None
            sname = ""
            stype = "USINT"
            bits = 8
            for ch in list(sub):
                tag = ch.tag.split("}")[-1]
                if tag == "SubIdx":
                    subidx = _parse_subidx(_text(ch))
                elif tag == "Name":
                    sname = _text(ch)
                elif tag == "Type":
                    stype = _text(ch) or stype
                elif tag == "BitSize":
                    try:
                        bits = int(_text(ch) or "8")
                    except ValueError:
                        bits = 8
            if subidx is None:
                continue
            subs.append({
                "sub": subidx,
                "name": sname,
                "type": stype,
                "bitSize": bits,
                "access": access,
            })
        datatypes[name] = subs

    objects_el = None
    for el in dict_el:
        if el.tag.endswith("Objects"):
            objects_el = el
            break
    if objects_el is None:
        for el in dict_el.iter():
            if el.tag.endswith("Objects"):
                objects_el = el
                break
    if objects_el is None:
        raise ValueError("ESI Dictionary has no Objects")

    entries = []
    for obj in list(objects_el):
        if not obj.tag.endswith("Object"):
            continue
        index = None
        oname = ""
        otype = ""
        comment = ""
        bits = 0
        access = "rw"
        pdo = ""
        for ch in list(obj):
            tag = ch.tag.split("}")[-1]
            if tag == "Index":
                index = _parse_index(_text(ch))
            elif tag == "Name":
                oname = _text(ch)
            elif tag == "Type":
                otype = _text(ch)
            elif tag == "Comment":
                comment = _text(ch)
            elif tag == "BitSize":
                try:
                    bits = int(_text(ch) or "0")
                except ValueError:
                    bits = 0
            elif tag == "Flags":
                for fch in list(ch):
                    ft = fch.tag.split("}")[-1]
                    if ft == "Access":
                        access = _text(fch, "rw").lower()
                    elif ft == "PdoMapping":
                        pdo = _text(fch).lower()
        if index is None:
            continue

        subs = datatypes.get(otype) or []
        if subs:
            for sub in subs:
                sub_comment = comment if sub["sub"] == 0 else ""
                entries.append(_entry(
                    index, sub["sub"],
                    name=sub["name"] or oname,
                    object_name=oname,
                    type_name=sub["type"],
                    bit_size=sub["bitSize"],
                    access=sub["access"] or access,
                    comment=sub_comment,
                    pdo=pdo,
                ))
        else:
            entries.append(_entry(
                index, 0,
                name=oname,
                object_name=oname,
                type_name=otype,
                bit_size=bits,
                access=access,
                comment=comment,
                pdo=pdo,
            ))
    entries.sort(key=lambda e: (e["index"], e["sub"]))
    return entries


def _entry(index, sub, name, object_name, type_name, bit_size, access, comment, pdo):
    codec = _codec_for(type_name)
    writable = access in ("rw", "wo")
    return {
        "index": index,
        "sub": sub,
        "indexHex": f"0x{index:04X}",
        "subHex": f"0x{sub:02X}",
        "name": name,
        "objectName": object_name,
        "type": type_name,
        "bitSize": bit_size,
        "access": access,
        "writable": writable,
        "comment": comment,
        "pdo": pdo,
        "group": _group_for(index),
        "kind": codec["kind"],
        "fmt": codec["fmt"],
        "size": codec["size"],
        "signed": codec["signed"],
    }


_catalog_cache = {}


# Which CoE objects the drive keeps in EEPROM.
#   eeprom  — user parameter record: 0x6637 = 1 takes the CoE value into the OD,
#             0x6637 = 2 writes the record and reboots.
#   derived — in the same record, but the firmware computes it (0x6637 = 1 overwrites a direct write).
#   own     — own EEPROM record with its own store command.
# Everything else is RAM only (0 / default after a reboot).
_STORAGE_EEPROM = {
    (0x6072, 0): "Max torque",
    (0x607F, 0): "Max profile velocity",
    (0x60FE, 0): "Digital input polarity",
    (0x6620, 1): "Damping factor current", (0x6620, 2): "Damping factor speed", (0x6620, 3): "Damping factor position",
    (0x6630, 0): "Torque constant", (0x6631, 0): "Coil resistance", (0x6632, 0): "Phase inductance",
    (0x6633, 0): "Rotor inertia", (0x6634, 0): "Damping", (0x6635, 0): "Resonance frequency",
    (0x6636, 0): "Zero position offset (homing writes it too)",
    (0x6640, 1): "Current bandwidth", (0x6640, 2): "Speed bandwidth", (0x6640, 3): "Position bandwidth",
    (0x6645, 1): "Position filter", (0x6645, 2): "Reserved 2", (0x6645, 3): "Reserved 3",
    (0x6645, 4): "Position prefilter", (0x6645, 5): "Feed-forward filter",
    (0x6646, 0): "Torque feedforward",
    (0x66F2, 0): "Factory max current",
    (0x66F4, 0): "Drive name",
}
_STORAGE_DERIVED = {
    (0x6629, 0): "computed from 0x6072 / 0x6630",
    (0x6073, 0): "mirror of 0x6629",
    (0x6660, 1): "computed from the bandwidths", (0x6660, 2): "computed from the bandwidths",
    (0x6660, 3): "computed from the bandwidths", (0x6660, 4): "computed from the bandwidths",
    (0x6660, 5): "computed from the bandwidths", (0x6660, 6): "computed from the bandwidths",
}
_STORAGE_OWN = {}
_ETC2_ONLY = {(0x6636, 0), (0x6646, 0), (0x66F2, 0), (0x66F4, 0)}


def storage_of(index, sub, writable=True, infineon=False):
    """('eeprom' | 'derived' | 'own' | 'ram' | '', note) for one CoE entry."""
    key = (int(index), int(sub))
    if key in _STORAGE_EEPROM and not (infineon and key in _ETC2_ONLY):
        return "eeprom", "Saved in EEPROM with “Save to EEPROM” (0x6637 = 1, then 2)."
    if key in _STORAGE_DERIVED and not infineon:
        return "derived", "In EEPROM, " + _STORAGE_DERIVED[key] + ". A direct write is overwritten on the next recalculation."
    if key in _STORAGE_OWN:
        return "own", "In EEPROM, " + _STORAGE_OWN[key] + "."
    if writable:
        return "ram", "RAM only: lost on reboot."
    return "", ""


def _annotate_storage(entries, infineon=False):
    for e in entries:
        kind, note = storage_of(e.get("index", 0), e.get("sub", 0), e.get("writable", False), infineon)
        e["storage"] = kind
        e["storageNote"] = note
    return entries


def load_catalog(infineon=False):
    """Object list of the ETC2 or of the Infineon drives, with the storage class per entry."""
    if infineon not in _catalog_cache:
        path = _JSON_PATH_INFINEON if infineon else _JSON_PATH
        _catalog_cache[infineon] = _annotate_storage(json.loads(path.read_text(encoding="utf-8")), infineon)
    return _catalog_cache[infineon]


def lookup(index, sub, catalog=None):
    catalog = catalog if catalog is not None else load_catalog()
    for e in catalog:
        if e["index"] == index and e["sub"] == sub:
            return e
    return None


def parse_write_value(raw, entry):
    """Parse a user string into a packable Python value for *entry*."""
    s = str(raw).strip()
    if not s:
        raise ValueError("empty value")
    kind = (entry or {}).get("kind") or "int"
    if kind == "string":
        return s
    if kind == "float":
        return float(s)
    if s.lower().startswith("0x"):
        return int(s, 16)
    if s.startswith("+"):
        s = s[1:]
    return int(s, 10)


def unpack_sdo(data, entry):
    """Decode SDO bytes using the catalog entry type."""
    kind = (entry or {}).get("kind") or "raw"
    if not data:
        return None
    raw = bytes(data)
    if kind == "string":
        return raw.split(b"\x00", 1)[0].decode("utf-8", errors="replace").strip()
    fmt = (entry or {}).get("fmt")
    size = int((entry or {}).get("size") or 0)
    if not fmt or size <= 0:
        if len(raw) >= 4:
            return struct.unpack("<I", raw[:4])[0]
        if len(raw) >= 2:
            return struct.unpack("<H", raw[:2])[0]
        return raw[0]
    if len(raw) < size:
        raw = raw + b"\x00" * (size - len(raw))
    val = struct.unpack("<" + fmt, raw[:size])[0]
    if fmt == "f":
        return float(val)
    return int(val)


def pack_sdo(value, entry):
    """Encode a Python value to SDO bytes for *entry*."""
    kind = (entry or {}).get("kind") or "int"
    if kind == "string":
        n = int((entry or {}).get("size") or 0)
        b = str(value).encode("ascii", errors="replace")
        if n > 0:
            b = (b[:n] + b"\x00" * n)[:n]
        return b
    fmt = (entry or {}).get("fmt") or "i"
    if kind == "float":
        return struct.pack("<" + fmt, float(value))
    return struct.pack("<" + fmt, int(value))


def format_value(value, entry):
    """Decimal + hex display helper."""
    if value is None:
        return {"text": "", "hex": ""}
    kind = (entry or {}).get("kind")
    if kind == "string":
        return {"text": str(value), "hex": ""}
    if kind == "float":
        return {"text": f"{float(value):.6g}", "hex": ""}
    iv = int(value)
    size = int((entry or {}).get("size") or 4)
    width = max(2, size * 2)
    if iv < 0:
        mask = (1 << (size * 8)) - 1
        hx = f"0x{(iv & mask):0{width}X}"
    else:
        hx = f"0x{iv:0{width}X}"
    return {"text": str(iv), "hex": hx}


if __name__ == "__main__":
    # python -m hdrive_etc.coe_dictionary <ESI file> <JSON file>
    import sys

    entries = parse_esi_dictionary(sys.argv[1])
    Path(sys.argv[2]).write_text(json.dumps(entries) + "\n", encoding="utf-8")
    print(f"Wrote {len(entries)} entries")
