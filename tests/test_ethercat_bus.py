"""EtherCAT: the EtherCAT-CAN bridge transport, against a fake bridge.

The process-data offsets are those of the bridge firmware's
bridge/src/bridge_pdo.h (ecat-can-bridge); the fake bridge
(p4core.ethercat_fake) follows its bridge/src/bridge.c.  Nothing here opens
a network interface or a CAN interface.
"""
import collections
import contextlib
import functools
import io
import os
import struct
import sys
import tempfile
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))

import can                                                    # noqa: E402
import canopen                                                # noqa: E402

from p4core import can_backend, cli, ethercat_bus as eb       # noqa: E402
from p4core.ethercat_fake import (FakeBridge, FakeBridgeTransport,  # noqa: E402
                                  FakePuck)
from p4core.session import Session                            # noqa: E402

F = eb.Frame


def frame(cob, data=b'', rtr=False, dlc=None):
    return F(cob, len(data) if dlc is None else dlc, eb.FLAG_RTR if rtr else 0,
             bytes(data))


class TestLayout(unittest.TestCase):
    """Byte offsets from bridge_pdo.h (br_out_t / br_in_t / br_slot_t)."""

    def test_sizes(self):
        self.assertEqual((eb.SLOT.size, eb.OUT_LEN, eb.IN_LEN), (12, 56, 64))

    def test_outputs_offsets(self):
        raw = eb.pack_outputs(0x11, 2, 0x22, 0x3344, [
            frame(0x601, b'\x40\x00\x10\x00\x00\x00\x00\x00'),
            frame(0x7FF, b'', rtr=True, dlc=3)])
        self.assertEqual(len(raw), 56)
        self.assertEqual(raw[0], 0x11)                      # tx_seq
        self.assertEqual(raw[1], 2)                         # tx_count
        self.assertEqual(raw[2], 0x22)                      # sync_seq
        self.assertEqual(raw[3], 0)                         # control
        self.assertEqual(raw[4:6], b'\x44\x33')             # rx_ack LE
        self.assertEqual(raw[6:8], b'\0\0')                 # reserved
        self.assertEqual(raw[8:10], b'\x01\x06')            # tx[0].cob_id
        self.assertEqual(raw[10], 8)                        # tx[0].dlc
        self.assertEqual(raw[11], 0)                        # tx[0].flags
        self.assertEqual(raw[12:20], b'\x40\x00\x10\x00\0\0\0\0')
        self.assertEqual(raw[20:22], b'\xFF\x07')           # tx[1] at 8 + 12
        self.assertEqual((raw[22], raw[23]), (3, 1))        # dlc 3, RTR
        self.assertEqual(raw[32:], bytes(24))               # tx[2], tx[3] empty
        o = eb.unpack_outputs(raw)
        self.assertEqual((o.tx_seq, o.tx_count, o.sync_seq, o.rx_ack),
                         (0x11, 2, 0x22, 0x3344))
        self.assertEqual(o.slots[1], F(0x7FF, 3, 1, bytes(8)))

    def test_cob_id_is_masked_to_11_bits(self):
        raw = eb.pack_outputs(1, 1, 0, 0, [frame(0xF80, b'\1')])
        self.assertEqual(raw[8:10], b'\x80\x07')

    def test_inputs_offsets(self):
        raw = bytearray(64)
        raw[0], raw[1], raw[2], raw[3] = 0x05, 0x06, 2, 0x80 | 0x02
        raw[4:6] = b'\xFE\xFF'                              # rx_first_seq
        raw[6], raw[7] = 96, 12                             # tec, rec
        raw[8:10] = b'\x03\x00'                             # rx_dropped
        raw[10:12] = b'\x04\x00'                            # tx_dropped
        raw[12:14] = b'\x34\x12'                            # heartbeat
        raw[14:16] = b'\x09\x00'                            # rx_pending
        raw[16:28] = b'\x81\x05\x08\x00' + b'\x43\x00\x10\x00\x92\x01\x02\x00'
        raw[28:40] = b'\x7F\x07\x01\x00' + b'\x00' + bytes(7)
        raw[40:52] = b'\x55\x05\x08\x00' + bytes(8)         # beyond rx_count
        i = eb.unpack_inputs(bytes(raw))
        self.assertEqual((i.tx_seq_ack, i.sync_seq_ack, i.rx_count, i.can_status),
                         (5, 6, 2, 0x82))
        self.assertEqual((i.rx_first_seq, i.tec, i.rec), (0xFFFE, 96, 12))
        self.assertEqual((i.rx_dropped, i.tx_dropped, i.heartbeat, i.rx_pending),
                         (3, 4, 0x1234, 9))
        self.assertEqual(len(i.slots), 2)
        self.assertEqual(i.slots[0], F(0x581, 8, 0, b'\x43\x00\x10\x00\x92\x01\x02\x00'))
        self.assertEqual(i.slots[1], F(0x77F, 1, 0, bytes(8)))
        self.assertEqual(eb.pack_inputs(
            tx_seq_ack=5, sync_seq_ack=6, can_status=0x82, rx_first_seq=0xFFFE,
            tec=96, rec=12, rx_dropped=3, tx_dropped=4, heartbeat=0x1234,
            rx_pending=9, frames=i.slots), bytes(raw[:40]) + bytes(24))

    def test_seq_helpers(self):
        self.assertEqual(eb.next_seq8(254), 255)
        self.assertEqual(eb.next_seq8(255), 1)              # skips 0
        self.assertTrue(eb.seq16_newer(1, 0xFFFF))
        self.assertFalse(eb.seq16_newer(5, 5))
        self.assertFalse(eb.seq16_newer(4, 5))

    def test_port_strings(self):
        self.assertTrue(eb.is_ethercat_port('EtherCAT:enp3s0'))
        self.assertTrue(eb.is_ethercat_port('ethercat:eth1'))
        self.assertFalse(eb.is_ethercat_port('can0'))
        self.assertFalse(eb.is_ethercat_port(0))
        self.assertEqual(eb.nic_of(eb.ethercat_port('enp3s0')), 'enp3s0')


class Rig:
    """BridgeMaster and FakeBridge stepped by hand, one cycle at a time."""

    def __init__(self, latency=0, state=eb.STATE_OP, bridge=None, **master_kw):
        self.bridge = bridge or FakeBridge()
        self.bridge.al_state = state
        self.master = eb.BridgeMaster(**master_kw)
        self.latency = latency
        self.delay = collections.deque()
        self.out = self.master.build_outputs(False)
        self.received = []
        self.outputs_seen = []

    def cycle(self, n=1, can_send=None):
        for _ in range(n):
            if can_send is None:
                send = self.bridge.al_state == eb.STATE_OP
            else:
                send = can_send
            self.outputs_seen.append(eb.unpack_outputs(self.out))
            self.delay.append(self.bridge.step(self.out))
            if len(self.delay) > self.latency:
                self.received += self.master.on_inputs(self.delay.popleft())
            self.out = self.master.build_outputs(send)

    def run_until(self, cond, limit=500):
        for _ in range(limit):
            if cond():
                return
            self.cycle()
        raise AssertionError('condition not reached in {} cycles'.format(limit))


def frames(n, base=0x200):
    return [frame(base + i, bytes([i & 0xFF, i >> 8])) for i in range(n)]


class TestHandshake(unittest.TestCase):

    def test_one_batch(self):
        rig = Rig()
        rig.cycle(2)
        sent = frames(3)
        for f in sent:
            rig.master.queue(f)
        rig.run_until(lambda: len(rig.bridge.wire) == 3)
        self.assertEqual([(f.cob_id, f.data[:f.dlc]) for f in rig.bridge.wire],
                         [(f.cob_id, f.data) for f in sent])
        rig.cycle(2)
        self.assertEqual(rig.master.tx_seq, rig.bridge.last_tx_seq)
        self.assertTrue(rig.master.idle)
        self.assertEqual(len(rig.bridge.wire), 3)           # sent exactly once

    def test_more_than_four_frames_go_in_batches_in_order(self):
        for latency in (0, 1, 3):
            with self.subTest(latency=latency):
                rig = Rig(latency=latency)
                rig.cycle(4)
                sent = frames(10)
                for f in sent:
                    rig.master.queue(f)
                rig.run_until(lambda: len(rig.bridge.wire) == 10)
                rig.cycle(10)
                self.assertEqual([f.cob_id for f in rig.bridge.wire],
                                 [f.cob_id for f in sent])
                self.assertTrue(all(o.tx_count <= 4 for o in rig.outputs_seen))
                batches = sorted({(o.tx_seq, o.tx_count) for o in rig.outputs_seen
                                  if o.tx_count})
                self.assertEqual([n for _seq, n in batches], [4, 4, 2])
                self.assertEqual(rig.master.frames_tx, 10)

    def test_queue_full_holds_the_ack(self):
        rig = Rig()
        rig.cycle(2)
        rig.bridge.can_running = False                      # nothing leaves
        sent = frames(40)
        for f in sent:
            rig.master.queue(f)
        rig.cycle(40)
        self.assertEqual(len(rig.bridge.can_txq), 32)        # 8 batches of 4
        self.assertNotEqual(rig.master.tx_seq, rig.bridge.last_tx_seq)
        self.assertEqual(len(rig.master.batch), 4)          # the 9th, held
        self.assertEqual(len(rig.master.txq), 4)
        rig.bridge.can_running = True
        rig.run_until(lambda: len(rig.bridge.wire) == 40)
        rig.cycle(5)
        self.assertEqual([f.cob_id for f in rig.bridge.wire],
                         [f.cob_id for f in sent])
        self.assertEqual(rig.bridge.tx_dropped + rig.bridge.tx_bad, 0)

    def test_partial_room_is_not_enough(self):
        """The bridge takes a batch only if all of it fits."""
        rig = Rig()
        rig.cycle(2)
        rig.bridge.can_running = False
        for f in frames(29):
            rig.master.queue(f)
        rig.cycle(20)
        self.assertEqual(len(rig.bridge.can_txq), 29)        # 3 free
        for f in frames(4, base=0x300):
            rig.master.queue(f)
        rig.cycle(10)
        self.assertEqual(len(rig.bridge.can_txq), 29)        # 4 > 3: held
        rig.bridge.can_txq.popleft()                         # one leaves
        rig.cycle(3)
        self.assertEqual(len(rig.bridge.can_txq), 32)

    def test_bad_dlc_is_dropped_and_counted(self):
        bridge = FakeBridge()
        bridge.al_state = eb.STATE_OP
        bridge.can_running = False
        raw = bytearray(eb.pack_outputs(1, 2, 0, 0, [frame(0x123, b'\1'),
                                                     frame(0x124, b'\2')]))
        raw[8 + 12 + 2] = 9                                  # tx[1].dlc = 9
        inputs = eb.unpack_inputs(bridge.step(bytes(raw)))
        self.assertEqual(inputs.tx_seq_ack, 1)
        self.assertEqual(inputs.tx_dropped, 1)
        self.assertEqual([f.cob_id for f in bridge.can_txq], [0x123])

    def test_rx_window_is_acked_and_released(self):
        for latency in (0, 2):
            with self.subTest(latency=latency):
                rig = Rig(latency=latency)
                rig.cycle(3)
                incoming = frames(10, base=0x580)
                for f in incoming:
                    rig.bridge.can_receive(f)
                rig.run_until(lambda: len(rig.received) == 10)
                rig.cycle(10)
                self.assertEqual([f.cob_id for f in rig.received],
                                 [f.cob_id for f in incoming])   # once each
                self.assertEqual(len(rig.bridge.rx_ring), 0)
                self.assertEqual(rig.bridge.rx_first_seq, 11)
                self.assertEqual(rig.master.rx_ack, 10)

    def test_rx_seq_wraps(self):
        rig = Rig(bridge=FakeBridge(rx_first_seq=0xFFFD))
        rig.cycle(2)
        for f in frames(9, base=0x700):
            rig.bridge.can_receive(f)
        rig.run_until(lambda: len(rig.received) == 9)
        rig.cycle(5)
        self.assertEqual(len(rig.received), 9)
        self.assertEqual(rig.bridge.rx_first_seq, (0xFFFD + 9) & 0xFFFF)

    def test_rx_ring_overflow_counts_drops(self):
        rig = Rig()
        rig.cycle(2)
        for f in frames(70, base=0x180):
            rig.bridge.can_receive(f)
        rig.run_until(lambda: len(rig.received) == 64)
        rig.cycle(5)
        self.assertEqual(len(rig.received), 64)
        self.assertEqual(rig.master.last.rx_dropped, 6)

    def test_ack_outside_the_window_is_ignored(self):
        bridge = FakeBridge(rx_first_seq=100)
        bridge.al_state = eb.STATE_OP
        for f in frames(3):
            bridge.can_receive(f)
        bridge.step(eb.pack_outputs(0, 0, 0, 500))           # stale master
        self.assertEqual((len(bridge.rx_ring), bridge.rx_first_seq), (3, 100))
        bridge.step(eb.pack_outputs(0, 0, 0, 99))            # = first - 1
        self.assertEqual(len(bridge.rx_ring), 3)
        bridge.step(eb.pack_outputs(0, 0, 0, 101))           # two consumed
        self.assertEqual((len(bridge.rx_ring), bridge.rx_first_seq), (1, 102))

    def test_sync_follows_the_cycle_frames(self):
        rig = Rig()
        rig.cycle(2)
        rig.master.queue(frame(0x201, b'\1\2'))
        rig.master.queue(frame(0x301, b'\3'))
        rig.master.request_sync()
        rig.run_until(lambda: len(rig.bridge.wire) == 3)
        rig.cycle(5)
        self.assertEqual([(f.cob_id, f.dlc) for f in rig.bridge.wire],
                         [(0x201, 2), (0x301, 1), (0x080, 0)])
        self.assertEqual(rig.master.syncs_tx, 1)

    def test_sync_every_cycle(self):
        rig = Rig(sync_every_cycle=True)
        rig.cycle(21)
        syncs = [f for f in rig.bridge.wire if f.cob_id == 0x080]
        self.assertGreaterEqual(len(syncs), 18)              # one per round trip
        # the last one stepped is still on its way to the bridge
        self.assertEqual(len(syncs), rig.master.syncs_tx - 1)

    def test_nothing_goes_out_before_op_and_nothing_is_replayed(self):
        rig = Rig(state=eb.STATE_SAFEOP)
        rig.cycle(3)
        rig.master.queue(frame(0x123, b'\xAA'))
        rig.master.request_sync()
        # Even a master that steps tx_seq in SAFEOP: the bridge only follows.
        rig.cycle(5, can_send=True)
        self.assertEqual(rig.bridge.wire, [])
        self.assertEqual(rig.bridge.last_tx_seq, rig.master.tx_seq)
        rig.bridge.al_state = eb.STATE_OP
        rig.cycle(5)
        self.assertEqual(rig.bridge.wire, [])                # no replay in OP
        rig.master.queue(frame(0x124, b'\xBB'))
        rig.run_until(lambda: rig.bridge.wire)
        self.assertEqual([f.cob_id for f in rig.bridge.wire], [0x124])

    def test_frames_received_in_safeop(self):
        rig = Rig(state=eb.STATE_SAFEOP)
        rig.cycle(2)
        rig.bridge.can_receive(frame(0x77F, b'\0'))          # boot-up
        rig.run_until(lambda: rig.received)
        self.assertEqual(rig.received[0].cob_id, 0x77F)

    def test_master_resyncs_after_a_bridge_restart(self):
        rig = Rig()
        rig.cycle(2)
        for f in frames(9, base=0x580):
            rig.bridge.can_receive(f)
        for f in frames(9):
            rig.master.queue(f)
        rig.run_until(lambda: len(rig.received) == 9 and len(rig.bridge.wire) == 9)
        # The bridge reboots: fresh sequence numbers, SAFEOP, then OP.
        rig.bridge = FakeBridge(rx_first_seq=1)
        rig.bridge.al_state = eb.STATE_SAFEOP
        with self.assertLogs('p4core.ethercat_bus', 'WARNING'):
            rig.cycle(3)
        rig.bridge.al_state = eb.STATE_OP
        rig.bridge.can_receive(frame(0x77F, b'\x05'))
        rig.master.queue(frame(0x605, b'\x40\x00\x10\x00\0\0\0\0'))
        rig.run_until(lambda: len(rig.received) == 10 and rig.bridge.wire)
        self.assertEqual(rig.received[-1].cob_id, 0x77F)
        self.assertEqual([f.cob_id for f in rig.bridge.wire], [0x605])
        self.assertEqual(rig.master.resyncs, 1)


def make_bus(**kw):
    transport = kw.pop('transport', None) or FakeBridgeTransport(
        latency=kw.pop('latency', 1))
    bus = eb.EtherCATBus('fake0', transport=transport, **kw)
    return bus, transport


class TestPortNames(unittest.TestCase):

    def test_short_name_and_old_saved_ports(self):
        self.assertEqual(eb.ethercat_port('enp0s31f6'), 'ECAT:enp0s31f6')
        for port in ('ECAT:enp0s31f6', 'EtherCAT:enp0s31f6', ' ecat:enp0s31f6 '):
            self.assertTrue(eb.is_ethercat_port(port))
            self.assertEqual(eb.nic_of(port), 'enp0s31f6')
        self.assertFalse(eb.is_ethercat_port('can0'))


class TestEtherCATBus(unittest.TestCase):

    def test_sync_frames_coalesce_into_the_sync_handshake(self):
        # A cyclic SYNC sender must not fill the frame queue (2026-11-04: the
        # ADC monitor's 0x080 broadcast task wedged the GUI behind a stalled bridge).
        bus, t = make_bus()
        try:
            t.bridge.can_running = False                     # nothing drains
            for _ in range(1000):
                bus.send(can.Message(arbitration_id=0x080, dlc=0, is_extended_id=False))
            self.assertEqual(len(bus._proto.txq), 0)
            t.bridge.can_running = True
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and not any(
                    f.cob_id == 0x080 for f in t.bridge.wire):
                time.sleep(0.01)
            syncs = [f for f in t.bridge.wire if f.cob_id == 0x080]
            self.assertTrue(syncs)
            self.assertLess(len(syncs), 10)                  # coalesced, not 1000
        finally:
            bus.shutdown()

    def test_send_waits_then_reports_a_stalled_bridge(self):
        bus, t = make_bus()
        try:
            t.bridge.can_running = False
            msg = can.Message(arbitration_id=0x601, data=[0x40, 0, 0x10, 0, 0, 0, 0, 0],
                              is_extended_id=False)
            # The bridge takes a few batches into its own queue first; then ours fills.
            with self.assertRaisesRegex(can.CanOperationError, 'not draining'):
                for _ in range(eb.EtherCATBus.MAX_QUEUE + 200):
                    bus.send(msg, timeout=0.05)
        finally:
            bus.shutdown()

    def test_send_and_receive(self):
        bus, t = make_bus()
        try:
            t.bridge.nodes.append(lambda f: [F(f.cob_id + 1, f.dlc, 0, f.data)]
                                  if f.cob_id == 0x123 else [])
            bus.send(can.Message(arbitration_id=0x123, data=[1, 2, 3],
                                 is_extended_id=False))
            msg = bus.recv(1.0)
            self.assertIsNotNone(msg)
            self.assertEqual((msg.arbitration_id, bytes(msg.data), msg.is_extended_id),
                             (0x124, b'\1\2\3', False))
            bus.send(can.Message(arbitration_id=0x700, is_remote_frame=True, dlc=1,
                                 is_extended_id=False))
            self.assertTrue(bus.wait_idle(1.0))
            time.sleep(0.01)
            rtr = [f for f in t.bridge.wire if f.cob_id == 0x700]
            self.assertEqual((rtr[0].dlc, rtr[0].flags), (1, eb.FLAG_RTR))
            self.assertEqual(bus.channel_info, 'EtherCAT fake0')
            self.assertTrue(bus.status()['operational'])
        finally:
            bus.shutdown()
        self.assertTrue(t.closed)
        self.assertEqual(t.bridge.al_state, eb.STATE_INIT)

    def test_received_frames_reach_recv(self):
        bus, t = make_bus()
        try:
            with t.lock:
                for f in frames(12, base=0x181):
                    t.bridge.can_receive(f)
            got = [bus.recv(1.0) for _ in range(12)]
            self.assertEqual([m.arbitration_id for m in got],
                             [0x181 + i for i in range(12)])
            self.assertIsNone(bus.recv(0.02))
        finally:
            bus.shutdown()

    def test_refuses_what_the_bridge_cannot_send(self):
        bus, _t = make_bus()
        try:
            with self.assertRaises(can.CanOperationError):
                bus.send(can.Message(arbitration_id=0x1234, is_extended_id=True))
            with self.assertRaises(can.CanOperationError):
                bus.send(can.Message(arbitration_id=0x123, is_extended_id=False,
                                     is_fd=True, data=bytes(12)))
        finally:
            bus.shutdown()

    def test_bus_state_follows_the_bridge(self):
        bus, t = make_bus()
        try:
            self.assertEqual(bus.state, can.BusState.ACTIVE)
            with t.lock:
                t.bridge.bus_off()
            time.sleep(0.05)
            self.assertEqual(bus.state, can.BusState.ERROR)
            self.assertTrue(bus.status()['bus_off'])
        finally:
            bus.shutdown()

    def test_no_op_means_no_bus(self):
        t = FakeBridgeTransport(op_after=None)               # stuck in SAFEOP
        with self.assertRaises(can.CanInitializationError) as cm:
            eb.EtherCATBus('fake0', transport=t, open_timeout=0.2)
        self.assertIn('not ready', str(cm.exception))
        self.assertTrue(t.closed)

    def test_link_loss_surfaces_as_can_error(self):
        bus, t = make_bus()
        try:
            def broken(_outputs):
                raise OSError(19, 'No such device')
            with self.assertLogs('p4core.ethercat_bus', 'ERROR'):
                t.exchange = broken
                time.sleep(0.05)
            with self.assertRaises(can.CanOperationError):
                bus.send(can.Message(arbitration_id=0x1, is_extended_id=False))
            with self.assertRaises(can.CanOperationError):
                bus.recv(0.1)
        finally:
            bus.shutdown()

    def test_pysoem_is_only_needed_when_used(self):
        with mock.patch.dict(sys.modules, {'pysoem': None}):
            with self.assertRaises(can.CanInitializationError) as cm:
                eb.EtherCATBus('enp3s0')
            self.assertIn('pysoem', str(cm.exception))
            with self.assertRaises(can.CanInitializationError):
                eb.scan_slaves('enp3s0')


class FakePysoem:
    """Just the pysoem 1.1 API PysoemTransport uses (names checked against
    pysoem 1.1.13's pysoem.pyx), with the slave backed by a FakeBridge."""
    NONE_STATE, INIT_STATE, PREOP_STATE, SAFEOP_STATE, OP_STATE = 0, 1, 2, 4, 8
    STATE_ACK = STATE_ERROR = 0x10

    def __init__(self, identity=(eb.VENDOR_ID, eb.PRODUCT_CODE), sizes=(56, 64)):
        self.identity, self.sizes = identity, sizes
        self.bridge = FakeBridge()
        self.masters = []
        self.writes = []
        pysoem = self

        class Slave:
            name, rev, al_status, is_lost = 'P4 Playground CAN Bridge', 1, 0, False
            man, id = identity

            def __init__(self):
                self.state = pysoem.PREOP_STATE
                self.output = bytes(sizes[0])
                self.input = bytes(sizes[1])

            def write_state(self):
                pysoem.writes.append(self.state)
                if self.state & pysoem.STATE_ACK:
                    self.state &= 0x0F
                pysoem.bridge.al_state = self.state & 0x0F
                return 1

            def state_check(self, expected, timeout=2000):
                return self.state

            def reconfig(self, timeout=500):
                return 0

            def recover(self, timeout=500):
                return 0

        class Master:
            always_release_gil = False
            expected_wkc = 3

            def __init__(self):
                pysoem.masters.append(self)
                self.slaves, self.closed = [], False
                self.state = 0

            def open(self, ifname):
                self.ifname = ifname

            def config_init(self):
                self.slaves = [Slave()]
                return 1

            def config_map(self):
                self.slaves[0].state = pysoem.SAFEOP_STATE
                pysoem.bridge.al_state = eb.STATE_SAFEOP
                return sum(sizes)

            def read_state(self):
                s = self.slaves[0]
                s.state = pysoem.bridge.al_state | (s.state & pysoem.STATE_ERROR)
                return s.state

            def send_processdata(self):
                self._out = self.slaves[0].output
                return 1

            def receive_processdata(self, timeout=2000):
                self.slaves[0].input = pysoem.bridge.step(self._out)
                return 3

            def write_state(self):
                pysoem.bridge.al_state = self.state

            def close(self):
                self.closed = True

        self.Master = Master

    @staticmethod
    def al_status_code_to_string(code):
        return 'test code'


class TestPysoemTransport(unittest.TestCase):

    def bus(self, pysoem):
        with mock.patch.dict(sys.modules, {'pysoem': pysoem}):
            return eb.EtherCATBus('EtherCAT:enp3s0')

    def test_opens_runs_and_closes(self):
        pysoem = FakePysoem()
        pysoem.bridge.nodes.append(FakePuck(127, {(0x1000, 0): b'\x92\x01\x02\x00'}))
        bus = self.bus(pysoem)
        try:
            master = pysoem.masters[0]
            self.assertEqual(master.ifname, 'enp3s0')
            self.assertTrue(master.always_release_gil)
            network = canopen.Network(bus)
            network.connect()
            node = network.add_node(127, canopen.ObjectDictionary())
            self.assertEqual(node.sdo.upload(0x1000, 0), b'\x92\x01\x02\x00')
            # The bridge falls out of OP with an error; the master acks it
            # and asks for OP again.
            slave = master.slaves[0]
            slave.state = pysoem.SAFEOP_STATE | pysoem.STATE_ERROR
            pysoem.bridge.al_state = eb.STATE_SAFEOP
            deadline = time.monotonic() + 2
            while pysoem.bridge.al_state != eb.STATE_OP and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(pysoem.bridge.al_state, eb.STATE_OP)
            self.assertIn(pysoem.SAFEOP_STATE + pysoem.STATE_ACK, pysoem.writes)
            self.assertEqual(node.sdo.upload(0x1000, 0), b'\x92\x01\x02\x00')
            network.disconnect()
        finally:
            bus.shutdown()
        self.assertTrue(master.closed)
        self.assertEqual(pysoem.bridge.al_state, eb.STATE_INIT)

    def test_wrong_slave_is_refused(self):
        pysoem = FakePysoem(identity=(0x408, 0x9252))
        with self.assertRaises(can.CanInitializationError) as cm:
            self.bus(pysoem)
        self.assertIn('0x9252', str(cm.exception))
        self.assertTrue(pysoem.masters[0].closed)

    def test_old_sii_is_refused(self):
        pysoem = FakePysoem(sizes=(4, 4))
        with self.assertRaises(can.CanInitializationError) as cm:
            self.bus(pysoem)
        self.assertIn('4/4 bytes', str(cm.exception))
        self.assertTrue(pysoem.masters[0].closed)

    def test_scan_lists_slaves(self):
        pysoem = FakePysoem()
        with mock.patch.dict(sys.modules, {'pysoem': pysoem}):
            found = eb.scan_slaves('enp3s0')
        self.assertEqual(len(found), 1)
        self.assertTrue(found[0]['bridge'])
        self.assertEqual((found[0]['vendor'], found[0]['product']), (0x408, 0xCA01))
        self.assertTrue(pysoem.masters[0].closed)


class TestCanopenThroughTheBridge(unittest.TestCase):
    """canopen's own SDO client, through the fake bridge, to a fake puck."""

    DEVICE_TYPE = struct.pack('<I', 0x00020192)
    NAME = b'P4 Puck (fake)'

    def setUp(self):
        self.transport = FakeBridgeTransport(latency=1)
        self.puck = FakePuck(127, {(0x1000, 0): self.DEVICE_TYPE,
                                   (0x1008, 0): self.NAME})
        self.transport.bridge.nodes.append(self.puck)
        factory = functools.partial(eb.EtherCATBus, transport=self.transport)
        patcher = mock.patch.object(eb, 'EtherCATBus', factory)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_sdo_upload_via_make_network(self):
        network = can_backend.make_network('EtherCAT:fake0')
        try:
            self.assertIsInstance(network.bus, can.BusABC)
            node = network.add_node(127, canopen.ObjectDictionary())
            self.assertEqual(node.sdo.upload(0x1000, 0), self.DEVICE_TYPE)
            self.assertEqual(node.sdo.upload(0x1008, 0), self.NAME)   # segmented
            self.assertEqual(self.puck.requests[0][:4], b'\x40\x00\x10\x00')
            wire = [f for f in self.transport.bridge.wire if f.cob_id == 0x67F]
            self.assertEqual(len(wire), 1 + 1 + 2)           # 2 inits + 2 segments
        finally:
            network.disconnect()
        self.assertTrue(self.transport.closed)

    def test_session_connects_and_scans(self):
        session = Session()
        session.connect('EtherCAT:fake0')
        try:
            self.assertFalse(session.fd_available)           # classic only
            self.assertEqual(session.port, 'EtherCAT:fake0')
            session.network.scanner.reset()
            session.network.scanner.search()                 # 127 requests
            deadline = time.monotonic() + 2.0
            while 127 not in session.network.scanner.nodes and \
                    time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(list(session.network.scanner.nodes), [127])
            node = session.raw_node(127)
            self.assertEqual(node.sdo.upload(0x1000, 0), self.DEVICE_TYPE)
        finally:
            session.disconnect()

    def test_fd_is_refused(self):
        with self.assertRaises(ValueError):
            can_backend.make_network('EtherCAT:fake0', fd=True)
        self.assertFalse(self.transport.opened)


class TestBackendAndCli(unittest.TestCase):

    def test_backend_leaves_ethercat_ports_alone(self):
        self.assertEqual(can_backend.probe_interface('EtherCAT:enp3s0')[:2],
                         (True, 'ok'))
        self.assertFalse(can_backend.iface_is_candlelight('EtherCAT:enp3s0'))

    def parser(self):
        parser, sub = cli.make_parser('t', 'test')
        cli.add_common_commands(sub)
        return parser

    def test_ethercat_option(self):
        p = self.parser()
        for argv in (['--ethercat', 'enp3s0', 'info'], ['info', '--ethercat', 'enp3s0']):
            a = p.parse_args(argv)
            self.assertEqual(cli.bus_port(a), 'ECAT:enp3s0')
        a = p.parse_args(['--can', 'can2', 'info'])
        self.assertEqual(cli.bus_port(a), 'can2')

    def test_can_and_ethercat_exclude_each_other(self):
        p = self.parser()
        with mock.patch('sys.stderr'), self.assertRaises(SystemExit):
            p.parse_args(['--can', 'can1', '--ethercat', 'eth0', 'info'])
        a = p.parse_args(['--can', 'can1', 'info', '--ethercat', 'eth0'])
        with self.assertRaises(ValueError):
            cli.bus_port(a)

    def test_main_connects_to_the_ethercat_port(self):
        ports = []

        class NoBus:
            def connect(self, port, fd=None):
                ports.append((port, fd))
                raise ConnectionError('no bridge')

            def disconnect(self):
                pass

        with contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()):
            code = cli.main(self.parser(), ['-q', '--ethercat', 'enp3s0', 'scan'],
                            session_factory=NoBus)
        self.assertEqual(code, cli.EXIT_NO_DEVICE)
        self.assertEqual(ports, [('ECAT:enp3s0', None)])


class TestNics(unittest.TestCase):

    def test_sysfs_lists_ethernet_devices_only(self):
        root = tempfile.mkdtemp()
        self.addCleanup(lambda: __import__('shutil').rmtree(root))

        def iface(name, type_, device=True, state='up'):
            os.makedirs(os.path.join(root, name, 'device' if device else ''),
                        exist_ok=True)
            with open(os.path.join(root, name, 'type'), 'w') as f:
                f.write(type_ + '\n')
            with open(os.path.join(root, name, 'operstate'), 'w') as f:
                f.write(state + '\n')

        iface('enp3s0', '1')
        iface('wlp2s0', '1', state='down')
        iface('lo', '772', device=False)
        iface('can0', '280')
        iface('docker0', '1', device=False)
        self.assertEqual(eb._sysfs_nics(root),
                         [('enp3s0', 'enp3s0 (up)'), ('wlp2s0', 'wlp2s0 (down)')])

    def test_list_nics_falls_back_without_pysoem(self):
        with mock.patch.dict(sys.modules, {'pysoem': None}), \
                mock.patch.object(eb, '_sysfs_nics', return_value=[('x', 'x')]):
            self.assertEqual(eb.list_nics(), [('x', 'x')])

    def test_list_nics_uses_pysoem_adapters(self):
        Adapter = collections.namedtuple('Adapter', 'name desc')
        fake = mock.Mock()
        fake.find_adapters.return_value = [Adapter('lo', b'lo'),
                                           Adapter('enp3s0', b'Intel I210')]
        with mock.patch.dict(sys.modules, {'pysoem': fake}):
            self.assertEqual(eb.list_nics(), [('enp3s0', 'enp3s0 (Intel I210)')])


if __name__ == '__main__':
    unittest.main()
