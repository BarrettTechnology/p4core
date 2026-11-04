"""A software EtherCAT-CAN bridge for tests: no NIC, no CAN adapter.

:class:`FakeBridge` follows the firmware's ``bridge/src/bridge.c`` step by
step (tx batch taken when tx_seq changes and only if the 32-frame CAN queue
has room for all of it, ack held otherwise; rx window of up to four frames
from a 64-frame ring, released by rx_ack within the window; one SYNC per
sync_seq change; CAN transmission only in OP, SAFEOP just follows the
sequence numbers).  Its CAN side is simulated: frames that leave the queue
are logged in ``wire`` and handed to the attached nodes, whose replies come
back into the ring.

:class:`FakeBridgeTransport` puts it behind the Transport interface of
``p4core.ethercat_bus`` (optionally with the inputs delayed by a few
cycles, as on a real line), and :class:`FakePuck` is a minimal CANopen SDO
server for the end-to-end tests.
"""

import collections
import struct
import threading

from .ethercat_bus import (CS_BUS_OFF, CS_RUNNING, FLAG_RTR, Frame, IN_LEN,
                           SLOTS, STATE_INIT, STATE_OP, STATE_SAFEOP,
                           Transport, pack_inputs, unpack_outputs)


class FakeBridge:
    """The bridge firmware's main-loop logic, in Python."""

    TX_QUEUE = 32       # can.c transmit queue
    RX_RING = 64        # can.c receive ring

    def __init__(self, rx_first_seq=1):
        self.al_state = STATE_INIT
        self.last_tx_seq = 0
        self.last_sync_seq = 0
        self.heartbeat = 0
        self.tx_bad = 0
        self.tx_dropped = 0
        self.rx_dropped = 0
        self.rx_ring = collections.deque()
        self.rx_first_seq = rx_first_seq & 0xFFFF
        self.can_txq = collections.deque()
        #: False holds the CAN transmit queue (a busy bus / no ACK).
        self.can_running = True
        self.can_status_bits = 0
        self.tec = 0
        self.rec = 0
        #: Every frame that went onto the simulated CAN bus, in order.
        self.wire = []
        #: Callables node(frame) -> iterable of reply Frames.
        self.nodes = []
        self.last_outputs = None
        self.last_inputs = bytes(IN_LEN)    # SM3 keeps the last image

    # -- can.c --------------------------------------------------------------
    def tx_free(self):
        return self.TX_QUEUE - len(self.can_txq)

    def can_receive(self, frame):
        """A frame arrives from the CAN bus (another node sent it)."""
        if len(self.rx_ring) >= self.RX_RING:
            self.rx_dropped = (self.rx_dropped + 1) & 0xFFFF
            return
        self.rx_ring.append(frame)

    def _rx_drop(self, n):
        for _ in range(n):
            self.rx_ring.popleft()
        self.rx_first_seq = (self.rx_first_seq + n) & 0xFFFF

    def run_can(self, max_frames=None):
        """Transmit queued frames onto the simulated bus."""
        sent = 0
        while self.can_running and self.can_txq and (
                max_frames is None or sent < max_frames):
            frame = self.can_txq.popleft()
            self.wire.append(frame)
            sent += 1
            for node in list(self.nodes):
                for reply in node(frame) or ():
                    self.can_receive(reply)
        return sent

    # -- bridge.c -----------------------------------------------------------
    def _apply_rx_ack(self, ack):
        base = (self.rx_first_seq - 1) & 0xFFFF
        n = (ack - base) & 0xFFFF
        if n != 0 and n <= len(self.rx_ring):
            self._rx_drop(n)

    def _handle_outputs(self, o):
        self._apply_rx_ack(o.rx_ack)
        if o.tx_seq != 0 and o.tx_seq != self.last_tx_seq:
            n = min(o.tx_count, SLOTS)
            if self.tx_free() >= n:
                for s in o.slots[:n]:
                    if s.dlc > 8:
                        self.tx_bad += 1
                        continue
                    self.can_txq.append(Frame(s.cob_id & 0x7FF, s.dlc,
                                              s.flags & FLAG_RTR, bytes(s.data)))
                self.last_tx_seq = o.tx_seq
            # else: queue full, tx_seq stays unacknowledged
        if (o.sync_seq != 0 and o.sync_seq != self.last_sync_seq
                and self.tx_free() >= 1):
            self.can_txq.append(Frame(0x080, 0, 0, bytes(8)))
            self.last_sync_seq = o.sync_seq

    def _build_inputs(self):
        self.heartbeat = (self.heartbeat + 1) & 0xFFFF
        status = CS_RUNNING | self.can_status_bits
        return pack_inputs(
            tx_seq_ack=self.last_tx_seq, sync_seq_ack=self.last_sync_seq,
            can_status=status, rx_first_seq=self.rx_first_seq, tec=self.tec,
            rec=self.rec, rx_dropped=self.rx_dropped,
            tx_dropped=self.tx_dropped + self.tx_bad, heartbeat=self.heartbeat,
            rx_pending=min(len(self.rx_ring), 0xFFFF),
            frames=list(self.rx_ring)[:SLOTS])

    def step(self, outputs_raw):
        """One main-loop pass (bridge_step), then the CAN side runs.
        Returns the TxPDO image the master reads."""
        if self.al_state in (STATE_SAFEOP, STATE_OP):
            o = unpack_outputs(outputs_raw)
            self.last_outputs = o
            if self.al_state == STATE_OP:
                self._handle_outputs(o)
            else:
                self._apply_rx_ack(o.rx_ack)
                self.last_tx_seq = o.tx_seq
                self.last_sync_seq = o.sync_seq
            self.run_can()
            self.last_inputs = self._build_inputs()
        return self.last_inputs

    def bus_off(self, on=True):
        self.can_status_bits = CS_BUS_OFF if on else 0
        self.tec = 255 if on else 0


class FakeBridgeTransport(Transport):
    """A Transport over a FakeBridge.  open() puts the bridge in SAFEOP and
    it reaches OP *op_after* cycles later; *latency* delays the inputs the
    master sees by that many cycles."""

    def __init__(self, bridge=None, op_after=3, latency=0):
        self.bridge = bridge or FakeBridge()
        self.op_after = op_after
        self.latency = latency
        self._delay = collections.deque()
        self.lock = threading.Lock()
        self.opened = False
        self.closed = False

    def open(self):
        self.bridge.al_state = STATE_SAFEOP
        self.al_state = STATE_SAFEOP
        self.opened = True

    def exchange(self, outputs):
        with self.lock:
            self.cycles += 1
            if self.bridge.al_state == STATE_SAFEOP and self.op_after is not None:
                if self.op_after <= 0:
                    self.bridge.al_state = STATE_OP
                else:
                    self.op_after -= 1
            inputs = self.bridge.step(outputs)
            self._delay.append(inputs)
            if len(self._delay) > self.latency:
                return self._delay.popleft()
            return None

    @property
    def operational(self):
        return self.bridge.al_state == STATE_OP

    def poll_state(self):
        self.al_state = self.bridge.al_state
        self.error = None if self.operational else 'bridge in state {}'.format(
            self.al_state)

    def close(self):
        self.bridge.al_state = STATE_INIT
        self.closed = True


class FakePuck:
    """A CANopen node that answers SDO uploads (expedited and segmented)
    from a dict {(index, sub): bytes}; enough for canopen's SDO client."""

    def __init__(self, node_id, objects):
        self.node_id = node_id
        self.objects = dict(objects)
        self.requests = []
        self._upload = None     # (data, offset, toggle)

    def _reply(self, data):
        return [Frame(0x580 + self.node_id, 8, 0, bytes(data).ljust(8, b'\0'))]

    def _abort(self, index, sub, code):
        return self._reply(struct.pack('<BHBI', 0x80, index, sub, code))

    def __call__(self, frame):
        if frame.cob_id != 0x600 + self.node_id or frame.dlc != 8:
            return []
        data = bytes(frame.data)
        self.requests.append(data)
        ccs = data[0] >> 5
        if ccs == 2:                                    # initiate upload
            index, sub = struct.unpack_from('<HB', data, 1)
            value = self.objects.get((index, sub))
            if value is None:
                return self._abort(index, sub, 0x06020000)
            if len(value) <= 4:
                cmd = 0x43 | ((4 - len(value)) << 2)
                return self._reply(struct.pack('<BHB', cmd, index, sub)
                                   + value.ljust(4, b'\0'))
            self._upload = [value, 0, 0]
            return self._reply(struct.pack('<BHBI', 0x41, index, sub, len(value)))
        if ccs == 3 and self._upload is not None:       # upload segment
            value, offset, toggle = self._upload
            chunk = value[offset:offset + 7]
            offset += len(chunk)
            last = offset >= len(value)
            cmd = (toggle << 4) | ((7 - len(chunk)) << 1) | (1 if last else 0)
            self._upload = None if last else [value, offset, toggle ^ 1]
            return self._reply(bytes([cmd]) + chunk.ljust(7, b'\0'))
        return []
