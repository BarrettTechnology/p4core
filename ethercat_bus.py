"""EtherCAT: CANopen to the pucks through the P4 EtherCAT-to-CAN bridge.

The bridge (P4 Playground board, ``ecat-can-bridge`` firmware, vendor 0x408,
product 0xCA01) is an EtherCAT slave that tunnels raw classic CAN frames.
It does not understand CANopen: SDO, NMT, PDO and SYNC are all done here,
by canopen, through :class:`EtherCATBus` -- a python-can bus, so it drops
into ``canopen.Network(bus=...)`` like any other adapter.

Layers, bottom up:

* the process-data layout (``pack_*`` / ``unpack_*``), which must match the
  firmware's ``bridge/src/bridge_pdo.h``: 56 bytes master -> bridge
  (RxPDO, SM2), 64 bytes bridge -> master (TxPDO, SM3), four 12-byte CAN
  slots each way;
* :class:`BridgeMaster`, the master side of the handshake (no I/O):
  a tx batch is taken when ``tx_seq`` changes and acknowledged in
  ``tx_seq_ack``; received frames are shown in a window of up to four from
  the bridge's 64-frame ring, released by ``rx_ack``; a change of
  ``sync_seq`` makes the bridge send one SYNC (0x080) after the frames;
* a transport, which moves one process-data image each way per cycle:
  :class:`PysoemTransport` (a real NIC, via pysoem, imported only when used)
  or ``p4core.ethercat_fake.FakeBridgeTransport`` (tests);
* :class:`EtherCATBus`, which runs the cycle on a background thread
  (1 ms by default) and turns frames into ``can.Message`` objects.

A port string ``ECAT:<nic>`` (e.g. ``ECAT:enp3s0``; ``EtherCAT:<nic>`` also accepted) selects this
path in ``can_backend.make_network``; ``--ethercat <nic>`` on the command
line builds it.

Throughput is at most four frames per round trip in each direction (about
2000 frames/s at 1 ms): plenty for SDO, NMT and a few pucks' PDOs, not a
full 1 Mbit/s bus.  Classic CAN, 11-bit identifiers only.
"""

import collections
import logging
import os
import platform
import queue
import struct
import threading
import time

import can

log = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Identity and process-data layout (bridge/src/bridge_pdo.h)
# ---------------------------------------------------------------------------
VENDOR_ID = 0x00000408
PRODUCT_CODE = 0x0000CA01

SLOTS = 4
#: tx_seq, tx_count, sync_seq, control, rx_ack, reserved
OUT_HDR = struct.Struct('<BBBBHH')
#: tx_seq_ack, sync_seq_ack, rx_count, can_status, rx_first_seq, tec, rec,
#: rx_dropped, tx_dropped, heartbeat, rx_pending
IN_HDR = struct.Struct('<BBBBHBBHHHH')
#: cob_id, dlc, flags, data[8]
SLOT = struct.Struct('<HBB8s')
OUT_LEN = OUT_HDR.size + SLOTS * SLOT.size      # 56
IN_LEN = IN_HDR.size + SLOTS * SLOT.size        # 64

FLAG_RTR = 0x01

CS_BUS_OFF = 0x01
CS_ERR_PASS = 0x02
CS_WARNING = 0x04
CS_LEC_SHIFT = 4
CS_RUNNING = 0x80

#: EtherCAT AL states (as SOEM / pysoem number them).
STATE_NONE, STATE_INIT, STATE_PREOP, STATE_BOOT, STATE_SAFEOP, STATE_OP = \
    0x00, 0x01, 0x02, 0x03, 0x04, 0x08
STATE_ERROR = 0x10
STATE_ACK = 0x10
STATE_NAMES = {STATE_NONE: 'NONE', STATE_INIT: 'INIT', STATE_PREOP: 'PREOP',
               STATE_BOOT: 'BOOT', STATE_SAFEOP: 'SAFEOP', STATE_OP: 'OP'}

#: The port string prefix that selects EtherCAT (case-insensitive).
#: Port strings: 'ECAT:<nic>' (short, for the GUI's narrow CAN Port choice).
#: 'EtherCAT:<nic>', from older saved settings, is still accepted.
PORT_PREFIX = 'ECAT:'
PORT_PREFIXES = ('ECAT:', 'EtherCAT:')

Frame = collections.namedtuple('Frame', 'cob_id dlc flags data')
Frame.__doc__ = """One CAN slot: 11-bit cob_id, dlc 0..8, flags (bit0 RTR),
data (bytes; the first dlc bytes are meaningful)."""

Outputs = collections.namedtuple(
    'Outputs', 'tx_seq tx_count sync_seq control rx_ack reserved slots')
Inputs = collections.namedtuple(
    'Inputs', 'tx_seq_ack sync_seq_ack rx_count can_status rx_first_seq tec '
              'rec rx_dropped tx_dropped heartbeat rx_pending slots')


def is_ethercat_port(port):
    """True if *port* is an ``ECAT:<nic>`` (or ``EtherCAT:<nic>``) port string."""
    return (isinstance(port, str)
            and any(port.strip().lower().startswith(p.lower()) for p in PORT_PREFIXES))


def ethercat_port(nic):
    """The port string for *nic*, e.g. ``ECAT:enp3s0``."""
    return PORT_PREFIX + nic


def nic_of(port):
    """The NIC name in an ``ECAT:<nic>`` (or ``EtherCAT:<nic>``) port string."""
    port = port.strip()
    for p in PORT_PREFIXES:
        if port.lower().startswith(p.lower()):
            return port[len(p):].strip()
    return port


def state_name(state):
    name = STATE_NAMES.get(state & 0x0F, '0x{:02X}'.format(state & 0x0F))
    return name + ('+ERROR' if state & STATE_ERROR else '')


def next_seq8(seq):
    """The next 8-bit handshake sequence number, skipping 0."""
    seq = (seq + 1) & 0xFF
    return seq or 1


def seq16_newer(seq, ref):
    """True if 16-bit sequence *seq* comes after *ref* (with wrap)."""
    return 0 < ((seq - ref) & 0xFFFF) < 0x8000


def _pack_slot(buf, offset, frame):
    data = bytes(frame.data[:8]).ljust(8, b'\0')
    SLOT.pack_into(buf, offset, frame.cob_id & 0x7FF, frame.dlc, frame.flags,
                   data)


def _unpack_slot(raw, offset):
    return Frame(*SLOT.unpack_from(raw, offset))


def pack_outputs(tx_seq, tx_count, sync_seq, rx_ack, frames=(), control=0):
    """The 56-byte RxPDO image (master -> bridge)."""
    buf = bytearray(OUT_LEN)
    OUT_HDR.pack_into(buf, 0, tx_seq & 0xFF, tx_count, sync_seq & 0xFF,
                      control, rx_ack & 0xFFFF, 0)
    for i, frame in enumerate(frames):
        _pack_slot(buf, OUT_HDR.size + i * SLOT.size, frame)
    return bytes(buf)


def unpack_outputs(raw):
    """An RxPDO image as Outputs (all four slots, valid or not)."""
    if len(raw) < OUT_LEN:
        raise ValueError('RxPDO is {} bytes, expected {}'.format(len(raw), OUT_LEN))
    hdr = OUT_HDR.unpack_from(raw, 0)
    slots = [_unpack_slot(raw, OUT_HDR.size + i * SLOT.size) for i in range(SLOTS)]
    return Outputs(*hdr, slots)


def pack_inputs(tx_seq_ack=0, sync_seq_ack=0, can_status=0, rx_first_seq=0,
                tec=0, rec=0, rx_dropped=0, tx_dropped=0, heartbeat=0,
                rx_pending=0, frames=()):
    """The 64-byte TxPDO image (bridge -> master); rx_count = len(frames)."""
    frames = list(frames)[:SLOTS]
    buf = bytearray(IN_LEN)
    IN_HDR.pack_into(buf, 0, tx_seq_ack & 0xFF, sync_seq_ack & 0xFF,
                     len(frames), can_status, rx_first_seq & 0xFFFF, tec, rec,
                     rx_dropped & 0xFFFF, tx_dropped & 0xFFFF,
                     heartbeat & 0xFFFF, rx_pending & 0xFFFF)
    for i, frame in enumerate(frames):
        _pack_slot(buf, IN_HDR.size + i * SLOT.size, frame)
    return bytes(buf)


def unpack_inputs(raw):
    """A TxPDO image as Inputs; slots holds the rx_count valid frames."""
    if len(raw) < IN_LEN:
        raise ValueError('TxPDO is {} bytes, expected {}'.format(len(raw), IN_LEN))
    hdr = IN_HDR.unpack_from(raw, 0)
    count = min(hdr[2], SLOTS)
    slots = [_unpack_slot(raw, IN_HDR.size + i * SLOT.size) for i in range(count)]
    return Inputs(*hdr, slots)


# ---------------------------------------------------------------------------
# Handshake, master side
# ---------------------------------------------------------------------------
class BridgeMaster:
    """The master half of the bridge handshake (bridge/README.md), without
    I/O.  Per cycle: ``on_inputs(raw)`` with the TxPDO just received returns
    the newly received frames, then ``build_outputs(can_send)`` returns the
    RxPDO to send next.

    *can_send* is False until the bridge is in OP: the bridge drops frames
    outside OP (in SAFEOP it only follows tx_seq), so no batch is started
    then.  The queue is unbounded here; EtherCATBus limits it.
    """

    def __init__(self, sync_every_cycle=False):
        self.sync_every_cycle = sync_every_cycle
        self.txq = collections.deque()
        self.synced = False
        self.tx_seq = 0
        self.sync_seq = 0
        self.rx_ack = 0
        self.batch = []
        self.last = None            # last Inputs seen
        self._syncs_wanted = 0
        self.frames_tx = 0
        self.frames_rx = 0
        self.syncs_tx = 0
        self.resyncs = 0

    def queue(self, frame):
        self.txq.append(frame)

    def request_sync(self):
        """Have the bridge send one SYNC (after this cycle's frames).  Requests
        coalesce: SYNCs asked for faster than the bridge can emit them (one per
        acknowledged cycle) collapse into one, like a timer that skips ticks."""
        self._syncs_wanted = 1

    @property
    def idle(self):
        """Nothing queued and the last batch acknowledged."""
        return not self.txq and not self.batch

    def on_inputs(self, raw):
        inp = unpack_inputs(raw)
        self.last = inp
        if not self.synced:
            if inp.heartbeat == 0:          # the MCU has not written yet
                return []
            # Take the bridge's sequence numbers as the starting point.  In
            # SAFEOP it follows whatever we write, so nothing gets replayed.
            self.tx_seq = inp.tx_seq_ack
            self.sync_seq = inp.sync_seq_ack
            self.rx_ack = (inp.rx_first_seq - 1) & 0xFFFF
            self.synced = True
        base = (inp.rx_first_seq - 1) & 0xFFFF
        # Normally the bridge's base trails our ack by at most one window.
        # Anything else means a restart on one side: start over from the
        # window it shows.
        if ((self.rx_ack - base) & 0xFFFF) > SLOTS:
            log.warning('EtherCAT bridge: rx sequence jumped (ack %d, window '
                        'from %d); resynchronising', self.rx_ack,
                        inp.rx_first_seq)
            self.rx_ack = base
            self.resyncs += 1
        received = []
        for i, frame in enumerate(inp.slots):
            seq = (inp.rx_first_seq + i) & 0xFFFF
            if seq16_newer(seq, self.rx_ack):
                received.append(frame)
                self.rx_ack = seq
        self.frames_rx += len(received)
        return received

    def build_outputs(self, can_send=True):
        inp = self.last
        if self.synced and can_send and inp is not None:
            if inp.tx_seq_ack == self.tx_seq:
                # The last batch (if any) is queued in the bridge.
                self.frames_tx += len(self.batch)
                self.batch = []
                if self.txq:
                    for _ in range(min(SLOTS, len(self.txq))):
                        self.batch.append(self.txq.popleft())
                    self.tx_seq = next_seq8(self.tx_seq)
            if inp.sync_seq_ack == self.sync_seq and (
                    self.sync_every_cycle or self._syncs_wanted):
                self.sync_seq = next_seq8(self.sync_seq)
                self.syncs_tx += 1
                if self._syncs_wanted:
                    self._syncs_wanted -= 1
        return pack_outputs(self.tx_seq, len(self.batch), self.sync_seq,
                            self.rx_ack, self.batch)


# ---------------------------------------------------------------------------
# Transports
# ---------------------------------------------------------------------------
class Transport:
    """Moves one process-data image each way per cycle.

    ``open()`` finds the bridge and asks for OP (raising
    can.CanInitializationError on failure); ``exchange(outputs)`` sends the
    56-byte RxPDO and returns the 64-byte TxPDO (or None if no frame came
    back); ``poll_state()`` checks the slave's AL state and recovers it,
    setting ``operational``, ``al_state``, ``al_status`` and ``error``;
    ``close()`` takes it back to INIT and releases the NIC.
    """
    operational = False
    al_state = STATE_NONE
    al_status = 0
    error = None
    cycles = 0
    bad_wkc = 0

    def open(self):
        raise NotImplementedError

    def exchange(self, outputs):
        raise NotImplementedError

    def poll_state(self):
        pass

    def close(self):
        pass


def _import_pysoem():
    try:
        import pysoem
    except ImportError as exc:
        raise can.CanInitializationError(
            'EtherCAT needs the pysoem package (pip install pysoem): {}'
            .format(exc)) from exc
    return pysoem


def _permission_hint():
    if platform.system() == 'Linux':
        return (' -- raw Ethernet access needs root, or: sudo setcap '
                'cap_net_raw,cap_net_admin+eip $(readlink -f $(which python3))')
    return ' -- is Npcap installed?'


class PysoemTransport(Transport):
    """A real EtherCAT master on *nic* (SOEM through pysoem).

    Only the bridge is taken to OP; any other slave on the line is left in
    SAFEOP.  *position* (0-based) picks the bridge when several are present;
    by default the first slave with the bridge identity is used.
    """

    #: SOEM timeouts, microseconds.
    RECEIVE_TIMEOUT_US = 2000
    STATE_TIMEOUT_US = 50000
    MONITOR_TIMEOUT_US = 500

    def __init__(self, nic, position=None):
        self.nic = nic
        self.position = position
        self.master = None
        self.slave = None
        self.slave_name = ''
        self._pysoem = None
        self._expected_wkc = None

    def open(self):
        pysoem = self._pysoem = _import_pysoem()
        master = pysoem.Master()
        try:
            master.always_release_gil = True    # GUI keeps running during I/O
        except AttributeError:                  # pysoem < 1.1
            pass
        try:
            master.open(self.nic)
        except Exception as exc:
            raise can.CanInitializationError(
                'cannot open {}: {}{}'.format(self.nic, exc, _permission_hint())
            ) from exc
        try:
            self._configure(master, pysoem)
        except BaseException:
            try:
                master.close()
            except Exception:
                pass
            raise
        self.master = master

    def _configure(self, master, pysoem):
        if master.config_init() <= 0:
            raise can.CanInitializationError(
                'no EtherCAT slaves found on {}'.format(self.nic))
        slaves = list(master.slaves)
        if self.position is not None:
            if not 0 <= self.position < len(slaves):
                raise can.CanInitializationError(
                    'no EtherCAT slave at position {} ({} found)'.format(
                        self.position, len(slaves)))
            pos = self.position
        else:
            matches = [i for i, s in enumerate(slaves)
                       if (s.man, s.id) == (VENDOR_ID, PRODUCT_CODE)]
            if not matches:
                found = ', '.join('{} 0x{:X}/0x{:X}'.format(s.name, s.man, s.id)
                                  for s in slaves)
                raise can.CanInitializationError(
                    'no EtherCAT-CAN bridge (vendor 0x{:X}, product 0x{:X}) '
                    'on {}; found: {}.  Was the bridge SII written?'.format(
                        VENDOR_ID, PRODUCT_CODE, self.nic, found))
            pos = matches[0]
        slave = slaves[pos]
        self.slave_name = slave.name
        master.config_map()
        if len(slave.output) != OUT_LEN or len(slave.input) != IN_LEN:
            raise can.CanInitializationError(
                'bridge process data is {}/{} bytes, expected {}/{} (old SII '
                'in the EEPROM?)'.format(len(slave.output), len(slave.input),
                                         OUT_LEN, IN_LEN))
        if slave.state_check(pysoem.SAFEOP_STATE, self.STATE_TIMEOUT_US) \
                != pysoem.SAFEOP_STATE:
            master.read_state()
            raise can.CanInitializationError(
                'bridge did not reach SAFEOP: {}'.format(
                    self._describe(slave, pysoem)))
        self.slave = slave
        self._expected_wkc = master.expected_wkc
        # One valid image before asking for OP, then ask; the cycle thread
        # watches it get there (poll_state).
        slave.output = bytes(OUT_LEN)
        master.send_processdata()
        master.receive_processdata(self.RECEIVE_TIMEOUT_US)
        slave.state = pysoem.OP_STATE
        slave.write_state()
        self.al_state = STATE_SAFEOP

    def _describe(self, slave, pysoem):
        code = slave.al_status
        try:
            text = pysoem.al_status_code_to_string(code)
        except Exception:
            text = '?'
        self.al_status = code
        return 'state {}, AL status 0x{:04X} ({})'.format(
            state_name(slave.state), code, text)

    def exchange(self, outputs):
        self.slave.output = outputs
        self.master.send_processdata()
        wkc = self.master.receive_processdata(self.RECEIVE_TIMEOUT_US)
        self.cycles += 1
        if wkc != self._expected_wkc:
            # Other slaves left in SAFEOP keep this short of the expectation,
            # so it is a statistic, not an error.  Stale inputs are harmless:
            # the handshake skips what it has already seen.
            self.bad_wkc += 1
        if wkc <= 0:
            return None
        return self.slave.input

    def poll_state(self):
        """Read the AL state; nudge the bridge back to OP the way SOEM's
        examples do (ack an error, SAFEOP -> OP, reconfigure, recover)."""
        pysoem, master, slave = self._pysoem, self.master, self.slave
        master.read_state()
        state = slave.state
        self.al_state = state
        if state == pysoem.OP_STATE:
            if not self.operational and self.error:
                log.info('EtherCAT bridge back in OP')
            self.operational = True
            return
        self.operational = False
        self.error = 'bridge left OP: ' + self._describe(slave, pysoem)
        if state == pysoem.SAFEOP_STATE + pysoem.STATE_ERROR:
            slave.state = pysoem.SAFEOP_STATE + pysoem.STATE_ACK
            slave.write_state()
        elif state == pysoem.SAFEOP_STATE:
            slave.state = pysoem.OP_STATE
            slave.write_state()
        elif state & pysoem.STATE_ERROR:
            slave.state = (state & 0x0F) + pysoem.STATE_ACK
            slave.write_state()
        elif state > pysoem.NONE_STATE:
            if slave.reconfig(self.MONITOR_TIMEOUT_US):
                slave.is_lost = False
        elif not slave.is_lost:
            slave.state_check(pysoem.OP_STATE, self.MONITOR_TIMEOUT_US)
            if slave.state == pysoem.NONE_STATE:
                slave.is_lost = True
                self.error = 'bridge lost (no answer on {})'.format(self.nic)
        if slave.is_lost:
            if slave.state == pysoem.NONE_STATE:
                if slave.recover(self.MONITOR_TIMEOUT_US):
                    slave.is_lost = False
            else:
                slave.is_lost = False

    def close(self):
        master, self.master = self.master, None
        if master is None:
            return
        try:
            master.state = self._pysoem.INIT_STATE
            master.write_state()
        except Exception:
            pass
        try:
            master.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# The python-can bus
# ---------------------------------------------------------------------------
class EtherCATBus(can.BusABC):
    """A python-can bus whose frames go through the EtherCAT-CAN bridge.

    ``EtherCATBus('enp3s0')`` opens the NIC with pysoem, takes the bridge
    to OP and starts the cycle thread; the constructor returns once the
    bridge is in OP and the handshake is synchronised, or raises
    can.CanInitializationError.  *transport* replaces the pysoem master
    (tests pass a fake).  *sync_every_cycle* has the bridge emit one SYNC
    per acknowledged cycle; ``request_sync()`` sends a single one.
    """

    #: Frames waiting on the host side before send() blocks.  The bridge drains
    #: at most 4 per cycle (~4000/s), so a full queue means it is behind by a
    #: quarter second, or not draining at all (CAN side stalled).
    MAX_QUEUE = 256
    #: How long send() waits for room when called with timeout=None.
    SEND_TIMEOUT = 1.0
    #: Cycles between AL-state checks in OP (10 when not in OP).
    STATE_POLL_CYCLES = 100

    def __init__(self, channel, transport=None, cycle_s=0.001,
                 sync_every_cycle=False, open_timeout=3.0, can_filters=None,
                 **kwargs):
        if is_ethercat_port(channel):
            channel = nic_of(channel)
        self.nic = channel
        self.channel_info = 'EtherCAT {}'.format(channel)
        self.cycle_s = cycle_s
        self._transport = transport or PysoemTransport(channel)
        self._proto = BridgeMaster(sync_every_cycle=sync_every_cycle)
        self._lock = threading.Lock()
        self._rxq = queue.Queue()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._fatal = None
        self._thread = None
        super().__init__(channel=channel, can_filters=can_filters, **kwargs)
        try:
            self._transport.open()
        except BaseException:
            self._stop.set()
            super().shutdown()
            raise
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name='ethercat-bridge {}'.format(channel))
        self._thread.start()
        if not self._ready.wait(open_timeout):
            reason = self._fatal or self._transport.error or (
                'no bridge heartbeat' if not self._proto.synced else
                'bridge did not reach OP (state {})'.format(
                    state_name(self._transport.al_state)))
            self.shutdown()
            raise can.CanInitializationError(
                'EtherCAT bridge on {} not ready: {}'.format(channel, reason))

    # -- the cycle thread ---------------------------------------------------
    def _run(self):
        transport, proto = self._transport, self._proto
        outputs = proto.build_outputs(False)
        next_t = time.monotonic()
        since_poll = 0
        try:
            transport.poll_state()
            while not self._stop.is_set():
                inputs = transport.exchange(outputs)
                since_poll += 1
                if inputs is not None:
                    with self._lock:
                        received = proto.on_inputs(inputs)
                    now = time.time()
                    for frame in received:
                        self._rxq.put(self._to_message(frame, now))
                # Every 100 cycles in OP; every 10 while getting there, or
                # when no frame came back.
                if since_poll >= self.STATE_POLL_CYCLES or (
                        since_poll >= 10 and (inputs is None
                                              or not transport.operational)):
                    transport.poll_state()
                    since_poll = 0
                operational = transport.operational
                if operational and proto.synced:
                    self._ready.set()
                with self._lock:
                    outputs = proto.build_outputs(operational)
                next_t += self.cycle_s
                delay = next_t - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_t = time.monotonic()   # fell behind: don't burst
        except Exception as exc:            # NIC gone, pysoem error, ...
            log.exception('EtherCAT cycle thread stopped')
            self._fatal = '{}: {}'.format(type(exc).__name__, exc)

    def _to_message(self, frame, timestamp):
        rtr = bool(frame.flags & FLAG_RTR)
        dlc = min(frame.dlc, 8)
        return can.Message(timestamp=timestamp, arbitration_id=frame.cob_id,
                           is_extended_id=False, is_remote_frame=rtr, dlc=dlc,
                           data=b'' if rtr else bytes(frame.data[:dlc]),
                           channel=self.channel_info, is_rx=True)

    # -- python-can interface -------------------------------------------------
    def send(self, msg, timeout=None):
        if self._fatal:
            raise can.CanOperationError('EtherCAT link lost: ' + self._fatal)
        if self._stop.is_set():
            raise can.CanOperationError('EtherCAT bus is shut down')
        if msg.is_extended_id or msg.arbitration_id > 0x7FF:
            raise can.CanOperationError(
                'EtherCAT bridge: 11-bit identifiers only (0x{:X})'.format(
                    msg.arbitration_id))
        if msg.is_error_frame:
            raise can.CanOperationError('EtherCAT bridge: cannot send error frames')
        if msg.dlc > 8 or len(msg.data) > 8:
            raise can.CanOperationError('EtherCAT bridge: classic CAN only '
                                        '(at most 8 data bytes)')
        # An is_fd flag on an <= 8-byte frame goes out as classic CAN.
        frame = Frame(msg.arbitration_id, msg.dlc,
                      FLAG_RTR if msg.is_remote_frame else 0,
                      b'' if msg.is_remote_frame else bytes(msg.data))
        # CANopen SYNC (0x080, no data) goes through the bridge's own SYNC
        # handshake instead of the frame queue: a cyclic SYNC sender (python-can's
        # broadcast manager) then can't flood the queue, it just coalesces.
        if frame.cob_id == 0x080 and frame.dlc == 0 and not frame.flags:
            self.request_sync()
            return
        deadline = time.monotonic() + (self.SEND_TIMEOUT if timeout is None else timeout)
        while True:
            with self._lock:
                if len(self._proto.txq) < self.MAX_QUEUE:
                    self._proto.queue(frame)
                    return
                last = self._proto.last
            if self._fatal:
                raise can.CanOperationError('EtherCAT link lost: ' + self._fatal)
            if time.monotonic() >= deadline:
                detail = ''
                if last is not None:
                    detail = ' (bridge CAN status 0x{:02X}, TEC {}, REC {}, pending {})'.format(
                        last.can_status, last.tec, last.rec, last.rx_pending)
                raise can.CanOperationError(
                    'EtherCAT bridge not draining its transmit queue: CAN side '
                    'stalled or bus saturated' + detail)
            time.sleep(self.cycle_s)

    def _recv_internal(self, timeout):
        deadline = None if timeout is None else time.monotonic() + timeout
        while True:
            if self._fatal and self._rxq.empty():
                raise can.CanOperationError('EtherCAT link lost: ' + self._fatal)
            wait = 0.1 if deadline is None else min(
                0.1, max(0.0, deadline - time.monotonic()))
            try:
                return self._rxq.get(timeout=wait), False
            except queue.Empty:
                if deadline is not None and time.monotonic() >= deadline:
                    return None, False

    def request_sync(self):
        """Have the bridge emit one SYNC (0x080) after the queued frames."""
        with self._lock:
            self._proto.request_sync()

    def flush_tx_buffer(self):
        with self._lock:
            self._proto.txq.clear()

    def wait_idle(self, timeout=1.0):
        """Wait until every queued frame has been taken by the bridge."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self._proto.idle:
                    return True
            time.sleep(self.cycle_s)
        return False

    @property
    def state(self):
        last = self._proto.last
        if last is None:
            return can.BusState.ACTIVE
        if last.can_status & CS_BUS_OFF:
            return can.BusState.ERROR
        if last.can_status & CS_ERR_PASS:
            return can.BusState.PASSIVE
        return can.BusState.ACTIVE

    @state.setter
    def state(self, new_state):
        raise NotImplementedError('the bridge sets its own CAN state')

    def status(self):
        """Bridge and link diagnostics as a dict (for a status line / log)."""
        t, p = self._transport, self._proto
        last = p.last
        out = {
            'nic': self.nic,
            'al_state': state_name(t.al_state),
            'al_status': t.al_status,
            'operational': t.operational,
            'error': self._fatal or t.error,
            'cycles': t.cycles,
            'bad_wkc': t.bad_wkc,
            'tx_queued': len(p.txq),
            'frames_tx': p.frames_tx,
            'frames_rx': p.frames_rx,
            'resyncs': p.resyncs,
        }
        if last is not None:
            out.update(
                can_status=last.can_status,
                bus_off=bool(last.can_status & CS_BUS_OFF),
                error_passive=bool(last.can_status & CS_ERR_PASS),
                warning=bool(last.can_status & CS_WARNING),
                tec=last.tec, rec=last.rec,
                rx_dropped=last.rx_dropped, tx_dropped=last.tx_dropped,
                heartbeat=last.heartbeat, rx_pending=last.rx_pending)
        return out

    def shutdown(self):
        if self._is_shutdown:
            return
        self._stop.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(1.0)
        try:
            self._transport.close()
        finally:
            super().shutdown()


# ---------------------------------------------------------------------------
# Discovery helpers (GUI / CLI)
# ---------------------------------------------------------------------------
def list_nics():
    """Network interfaces an EtherCAT master could use, as (name, label)
    pairs.  pysoem's adapter list when pysoem is installed (needed on
    Windows, where the names are \\Device\\NPF_{...}); else the Ethernet
    interfaces in /sys/class/net."""
    try:
        import pysoem
    except ImportError:
        pysoem = None
    if pysoem is not None:
        try:
            out = []
            for adapter in pysoem.find_adapters():
                desc = adapter.desc
                if isinstance(desc, bytes):
                    desc = desc.decode('utf-8', 'replace')
                if adapter.name == 'lo':
                    continue
                label = adapter.name if not desc or desc == adapter.name \
                    else '{} ({})'.format(adapter.name, desc)
                out.append((adapter.name, label))
            if out:
                return out
        except Exception:
            log.debug('pysoem.find_adapters failed', exc_info=True)
    return _sysfs_nics()


def _sysfs_nics(sys_net='/sys/class/net'):
    out = []
    try:
        names = sorted(os.listdir(sys_net))
    except OSError:
        return out
    for name in names:
        try:
            with open(os.path.join(sys_net, name, 'type')) as f:
                if f.read().strip() != '1':      # ARPHRD_ETHER only
                    continue
        except OSError:
            continue
        if not os.path.exists(os.path.join(sys_net, name, 'device')):
            continue                             # bridges, veth, docker0 ...
        try:
            with open(os.path.join(sys_net, name, 'operstate')) as f:
                state = f.read().strip()
        except OSError:
            state = '?'
        out.append((name, '{} ({})'.format(name, state)))
    return out


def scan_slaves(nic):
    """The EtherCAT slaves on *nic*, as dicts (position, name, vendor,
    product, revision, state, bridge).  Opens the NIC briefly (raw-socket
    rights needed) and leaves the slaves in PREOP/INIT; raises
    can.CanInitializationError if pysoem or the NIC is unavailable."""
    pysoem = _import_pysoem()
    master = pysoem.Master()
    try:
        master.open(nic)
    except Exception as exc:
        raise can.CanInitializationError(
            'cannot open {}: {}{}'.format(nic, exc, _permission_hint())) from exc
    try:
        found = []
        if master.config_init() > 0:
            master.read_state()
            for i, s in enumerate(master.slaves):
                found.append(dict(
                    position=i, name=s.name, vendor=s.man, product=s.id,
                    revision=s.rev, state=state_name(s.state),
                    bridge=(s.man, s.id) == (VENDOR_ID, PRODUCT_CODE)))
        return found
    finally:
        try:
            master.state = pysoem.INIT_STATE
            master.write_state()
        except Exception:
            pass
        master.close()
