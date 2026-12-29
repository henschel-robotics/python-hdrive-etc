"""The web server runs with and without the in-house extension."""

import sys

import pytest

from hdrive_etc import extension
from hdrive_etc import webserver as ws


def test_without_extension(monkeypatch):
    monkeypatch.setenv("HDRIVE_LAB", "0")
    ext = extension.load(ws)
    assert type(ext) is extension.Extension
    assert ext.busy() is None and ext.owned_slaves() == set() and ext.axis_exercise(1) == ("", "")
    assert ext.get(None, "/api/x", {}) is False and ext.post(None, "/api/x", {}) is False
    assert ext.page("<html>") == "<html>"


def test_package_missing(monkeypatch):
    monkeypatch.delenv("HDRIVE_LAB", raising=False)
    monkeypatch.setattr(extension, "__file__", "/nowhere/hdrive_etc/extension.py")
    monkeypatch.setitem(sys.modules, "hdrive_lab", None)
    monkeypatch.setitem(sys.modules, "hdrive_lab.extension", None)
    assert type(extension.load(ws)) is extension.Extension


@pytest.mark.parametrize("infineon", [False, True])
def test_object_list(infineon):
    entries = ws.load_catalog(infineon=infineon)
    keys = {(e["index"], e["sub"]) for e in entries}
    assert len(entries) > 200 and (0x6060, 0) in keys
    assert ((0x66F1, 1) in keys) is not infineon    # parameter seal: ETC2 only
