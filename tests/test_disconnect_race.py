"""Disconnecting while another thread uses the SDO mailbox (no hardware needed).

A mailbox call on a closed SOEM master is a segfault. The fake master records such a call instead.
"""

import threading
import time

import pytest

from hdrive_etc.bus import EtherCATBus
from hdrive_etc.exceptions import CommunicationError
from hdrive_etc.motor import MAILBOX_LOCK, _GuardedMaster


class FakeSlave:
    man = 2
    input = output = b""

    def __init__(self, master):
        self._m = master

    def sdo_read(self, index, sub, size=0):
        return self._m.mailbox()

    def sdo_write(self, index, sub, data):
        self._m.mailbox()


class FakeMaster:
    in_op = False

    def __init__(self, call_s=0.0):
        self.closed = False
        self.used_after_close = 0
        self.closes = 0
        self.calls = 0
        self.call_s = call_s
        self.in_call = threading.Event()
        self.slaves = [FakeSlave(self)]

    def mailbox(self):
        self.calls += 1
        self.in_call.set()
        time.sleep(self.call_s)
        if self.closed:
            self.used_after_close += 1
        return b"\x00\x00\x00\x00"

    def close(self):
        self.closes += 1
        self.closed = True


def make_bus(call_s=0.0):
    bus = EtherCATBus(adapter="fake", reconnect_lock=MAILBOX_LOCK)
    bus.master = FakeMaster(call_s)
    return bus, bus.master


def test_close_waits_for_the_running_call():
    bus, master = make_bus(call_s=0.3)
    slave = _GuardedMaster(bus, master).slaves[0]
    reader = threading.Thread(target=slave.sdo_read, args=(0x1008, 0))
    reader.start()
    assert master.in_call.wait(1.0)
    bus.close()
    reader.join(2.0)
    assert master.closed
    assert master.used_after_close == 0


def test_call_after_close_is_refused():
    bus, master = make_bus()
    slave = _GuardedMaster(bus, master).slaves[0]
    slave.sdo_read(0x1008, 0)
    bus.close()
    with pytest.raises(CommunicationError):
        slave.sdo_read(0x1008, 0)
    with pytest.raises(CommunicationError):
        slave.sdo_write(0x6637, 0, b"\x01")
    assert master.calls == 1


def test_parallel_close_with_many_readers():
    for _ in range(20):
        bus, master = make_bus(call_s=0.001)
        stop = threading.Event()

        def read():
            slave = _GuardedMaster(bus, master).slaves[0]
            while not stop.is_set():
                try:
                    slave.sdo_read(0x1008, 0)
                except CommunicationError:
                    return

        readers = [threading.Thread(target=read) for _ in range(4)]
        for t in readers:
            t.start()
        assert master.in_call.wait(1.0)
        closers = [threading.Thread(target=bus.close) for _ in range(2)]
        for t in closers:
            t.start()
        for t in closers + readers:
            t.join(3.0)
        stop.set()
        assert not any(t.is_alive() for t in closers + readers)
        assert master.closes == 1
        assert master.used_after_close == 0


def test_close_during_reconnect_does_not_close_twice():
    bus, master = make_bus()
    master.close()  # what the reconnect does before it retries
    bus._reconnecting.set()
    bus._check_stop = threading.Event()
    bus._check_thread = threading.Thread(target=bus._check_stop.wait)
    bus._check_thread.start()
    bus.close()
    assert master.closes == 1
    assert bus.master is None
