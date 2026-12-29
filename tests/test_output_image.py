"""A command written while a frame is under way must not be lost (no hardware needed)."""

from types import SimpleNamespace

from hdrive_etc.bus import keep_outputs, write_output


class LrwMaster:
    """Like SOEM: the answer of an LRW frame puts the sent outputs back into the process image."""

    def __init__(self):
        self.slaves = [SimpleNamespace(output=b"old")]
        self.wire = []

    def send_processdata(self):
        self.frame = self.slaves[0].output
        self.wire.append(self.frame)

    def receive_processdata(self):
        self.slaves[0].output = self.frame


def cycle(m, during=None):
    m.send_processdata()
    if during:
        write_output(m, 0, during)
    m.receive_processdata()


def test_plain_master_loses_the_command():
    m = LrwMaster()
    cycle(m, b"new")
    cycle(m)
    assert m.wire == [b"old", b"old"]


def test_command_is_in_the_next_frame():
    m = LrwMaster()
    keep_outputs(m)
    cycle(m, b"new")
    cycle(m)
    assert m.wire == [b"old", b"new"]


def test_new_master_starts_without_old_commands():
    m = LrwMaster()
    keep_outputs(m)
    cycle(m, b"enable")
    fresh = LrwMaster()
    keep_outputs(fresh)
    cycle(fresh)
    assert fresh.wire == [b"old"]
