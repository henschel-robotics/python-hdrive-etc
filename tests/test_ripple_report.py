"""Result of the torque ripple calibration −97, debug layout 29 (no hardware needed)."""

import pytest

from hdrive_etc import webserver as ws


class Motor:
    def __init__(self, answers):
        self.out, self.answers, self.seen = [4, 0, 0, 0, 100, 50, 0, 0], answers, []

    def get_debug_outputs(self):
        return list(self.out)

    def patch_debug_outputs(self, patch):
        for k, v in patch.items():
            self.out[k] = v
        self.seen.append(self.out[0])

    def get_status(self):
        return {"debug_values": self.answers.get(self.out[0], self.answers[None])}


def frame(*values, mark):
    return list(values) + [0.0] * (15 - len(values)) + [float(mark)]


def test_passed_and_layout_restored():
    m = Motor({29: frame(1, 22.72, 2.01, 22.55, 603, 17.8, 7.8, 51, mark=291), None: frame(mark=545)})
    r = ws._ripple_report(m)
    assert r["ok"] and r["result"] == 1 and r["waves"] == 51
    assert r["before_mA"] == pytest.approx(22.72) and r["inertia_gcm2"] == pytest.approx(603)
    assert m.seen == [29, 4] and m.out[0] == 4


@pytest.mark.parametrize("mark, unsupported", [(545, True), (-7, None)])
def test_no_report(mark, unsupported):
    m = Motor({None: frame(mark=mark)})
    r = ws._ripple_report(m)
    assert not r["ok"] and r.get("unsupported") is unsupported and m.out[0] == 4
