"""Process data entries of other slaves on the bus (no hardware needed)."""

import json

from hdrive_etc import bus_config

HDRIVE = {"rx_pdo": ["0x1605"], "tx_pdo": ["0x1A05"]}


def test_other_slave_does_not_keep_hdrive_process_data(tmp_path, monkeypatch):
    monkeypatch.setattr(bus_config, "KNOWN_PDOS", {})
    cfg = tmp_path / "ethercat_config.json"
    cfg.write_text(json.dumps({"default": HDRIVE, "slaves": {"0": HDRIVE}}))
    bus = [{"index": 0, "name": "EK1100", "product_code": "0x044C2C52"}, {"index": 1, "name": "HDrive17-ETC"}]
    assert bus_config.sync_pdo_topology(str(cfg), bus)
    slaves = json.loads(cfg.read_text())["slaves"]
    assert slaves == {"0": {"rx_pdo": [], "tx_pdo": []}, "1": HDRIVE}
    assert not bus_config.sync_pdo_topology(str(cfg), bus)
