"""Hooks for an in-house extension of the web server.

An extension is a package ``hdrive_lab`` next to this one. It is not part of the release;
without it every hook below does nothing. ``HDRIVE_LAB=0`` switches it off.
"""

import importlib
import os
import sys
from pathlib import Path


class Extension:
    """Default hooks. *web* is the running web server module."""

    infineon_blocked = ()  # more GUI paths the Infineon drives do not support

    def __init__(self, web):
        self.web = web

    def bridge_created(self, bridge):
        """A MotorBridge exists, nothing is connected yet."""

    def attach(self, bridge):
        """The bus is up."""

    def detach(self, bridge):
        """The bus is about to be closed."""

    def connected(self):
        """The GUI or the command line has connected a drive."""

    def axis_exercise(self, slave_index):
        """(short key, text) of a background motion on this axis."""
        return "", ""

    def owned_slaves(self):
        """Axes that a background motion owns: the GUI must not stop them."""
        return set()

    def busy(self):
        """Reason why no test may start now, or None."""
        return None

    def abort(self):
        """Emergency stop."""

    def get(self, handler, path, query):
        """Answer a GET request; True when it was answered."""
        return False

    def post(self, handler, path, query):
        """Answer a POST request; True when it was answered."""
        return False

    def page(self, html):
        """Last change to index.html before it is sent."""
        return html


def load(web):
    if os.environ.get("HDRIVE_LAB", "1") == "0":
        return Extension(web)
    root = Path(__file__).resolve().parent.parent
    if (root / "hdrive_lab" / "__init__.py").is_file() and str(root) not in sys.path:
        sys.path.append(str(root))
    try:
        module = importlib.import_module("hdrive_lab.extension")
    except ModuleNotFoundError as exc:
        if exc.name not in ("hdrive_lab", "hdrive_lab.extension"):
            print(f"[WARN] extension not loaded: {exc}")
        return Extension(web)
    return module.LabExtension(web)
