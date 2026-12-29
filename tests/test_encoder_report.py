"""Encoder calibration −99: report and short run (no hardware needed)."""

import pytest

from hdrive_etc import webserver as ws
from tests.test_ripple_report import Motor, frame


def test_encoder_report():
    m = Motor({30: frame(1, 41.4, 4.4, 0.17, -0.08, 627, 15.0, 8.0, 57, 736, 1, 93, 1, mark=301), None: frame(mark=545)})
    r = ws._encoder_report(m)
    assert r["ok"] and r["result"] == 1 and r["second_try"] and r["before_mdeg"] == pytest.approx(41.4)
    assert m.seen == [30, 4]
    assert ws._encoder_report(Motor({None: frame(mark=545)}))["unsupported"]


@pytest.mark.parametrize("on, packed", [(True, 45 | 256), (False, 45)])
def test_short_run_knob(on, packed):
    sent = []

    class Knob(Motor):
        def write_sdo(self, index, sub, value, data_type=None):
            sent.append((index, value, self.out[1]))

    m = Knob({})
    ws._set_encoder_refine(m, on)
    assert sent == [(0x6637, 61, packed)] and m.out[1] == 0
