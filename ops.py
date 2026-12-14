"""ops.py — the operations every P4 app offers, as plain functions.

These are the controllers the three apps share: each takes a connected
Session, the node ID(s) it acts on and a Reporter, does the job, and returns
a result.  They print nothing and show nothing; the command line and the GUI
are two ways of calling them.

  scan(session)                          node IDs on the bus
  info(session, node_id, flashloader)    a dict of what the puck is
  flash(session, node_id, path)          firmware; the node is reselected
  load_config(session, node_id, csv)     download, Save.All, reboot
  export_config(session, node_id, template, out)
  set_id(session, old_id, new_id)        NetCfg, reboot, PDO COB-ID remap
  pdo_id_changes(session, id, new_id)    what set_id would write, read-only
  reset(session, node_id)                NMT reset and wait for it
  wipe_nvm(session, node_id)             erase NV but the bus settings, reload the blank
  version(session, node_id)              firmware version and githash
  nv_save / nv_restore(session, node_id, path)   NV as JSON (p4core.nvjson)
  calibrate(session, node_id, steps)     p4core.calibrate.calibrate_all
  serial(session, node_id, value=None)   read, or set and save, 0x1018,4
"""

import collections
import datetime
import os
import time

from . import calibrate as _calibrate
from . import can_backend, config_csv, firmware, nvjson, nvsave
from . import flash as _flash
from .reporter import Reporter


class OperationError(RuntimeError):
    """An operation could not be carried out."""


def _reporter(reporter):
    return reporter or Reporter()


def scan(session, reporter=None):
    reporter = _reporter(reporter)
    reporter.status('Scanning the bus...')
    nodes = session.scan()
    reporter.note('Found {} node(s): {}'.format(len(nodes), nodes))
    return nodes


def require_on_bus(session, node_id):
    """Raise OperationError unless *node_id* answers (the last scan saw it,
    or it answers an 0x1000 upload: no bus scan)."""
    if node_id not in session.found_ids and not session.probe(node_id):
        raise OperationError('node {} not found on the bus (no answer to '
                             '0x1000)'.format(node_id))


# ---------------------------------------------------------------------------
# Info
# ---------------------------------------------------------------------------
def info(session, node_id, flashloader=False, reporter=None):
    """What *node_id* is: firmware, model, and a few live readings.

    *flashloader* also reads the flashloader version, which is only readable
    from inside the bootloader: the puck is rebooted into it and relaunched,
    so this is not passive.  Values that cannot be read are None.
    """
    reporter = _reporter(reporter)
    node = session.add_node(node_id)

    def sdo(name, sub=None):
        try:
            var = node.sdo[name] if sub is None else node.sdo[name][sub]
            return var.raw
        except Exception:
            return None

    try:
        firmware = _flash.read_version(node)
    except Exception:
        firmware = None
    product = sdo(0x1018, 2)
    result = dict(
        node_id=node_id,
        firmware=firmware,
        githash=nvjson.read_githash(node),
        product_code=product,
        model=can_backend.model_from_product_code(product)
        if product is not None else None,
        serial=sdo(0x1018, 4),
        pwm_hz=sdo(0x3001, 1),
        bus_voltage_v=None,
        temperature_c=sdo('Amplifier', 'Temperature'),
        flashloader=None,
    )
    bus = sdo('Amplifier', 'BusVoltage')
    if bus is not None:
        result['bus_voltage_v'] = bus / 10.0
    if flashloader:
        result['flashloader'] = _flash.read_flashloader_version(
            session.network, node_id, reporter)
        _wait_for_application(session, node_id, reporter)
    return result


def format_info(result):
    """info() as indented lines."""
    def show(value, fmt='{}'):
        return 'unknown' if value is None else fmt.format(value)
    lines = ['Node {}'.format(result['node_id']),
             '  Firmware:     {}'.format(show(result['firmware'])),
             '  Githash:      {}'.format(result.get('githash') or 'n/a')]
    if 'flashloader' in result and result['flashloader'] is not None:
        lines.append('  Flashloader:  {}'.format(result['flashloader']))
    lines += [
        '  Model:        {}  (product code {})'.format(
            show(result['model']), show(result['product_code'])),
        '  Serial:       {}'.format(serial_text(result['serial'])),
        '  PWM:          {}'.format(show(
            None if result['pwm_hz'] is None else result['pwm_hz'] / 1000.0,
            '{:.1f} kHz')),
        '  Bus voltage:  {}'.format(show(result['bus_voltage_v'], '{:.1f} V')),
        '  Temperature:  {}'.format(show(result['temperature_c'], '{} C')),
    ]
    return lines


# ---------------------------------------------------------------------------
# Serial number, 0x1018,4
# ---------------------------------------------------------------------------
SERIAL_KEY = 0xA5A5A5A5
#: An unprogrammed serial: 0xFFFFFFFF, the erased NV word (4.3.x, 5.0.6+).
#: 0 is a serial like any other (5.0.0-5.0.5 also read 0 when unset).
SERIAL_UNSET = 0xFFFFFFFF


def serial_set(value):
    """True for a programmed serial (not None or 0xFFFFFFFF)."""
    return value is not None and value != SERIAL_UNSET


def serial_text(value):
    """A serial for display: the number, 'not set', or 'unknown'."""
    if value is None:
        return 'unknown'
    return str(value) if serial_set(value) else 'not set'


def _read_serial(node):
    return int.from_bytes(node.sdo.upload(0x1018, 4)[:4], 'little')


def serial(session, node_id, value=None, reporter=None):
    """Read 0x1018,4, or with *value* write it, read it back and save it.

    A write on firmware with the serial key (firmware.serial_key) writes the
    key 0xA5A5A5A5 first, which unlocks one serial write.  The save is the
    communication range (nvsave.save_comm: Save.All on firmware without the
    ranges).  0xFFFFFFFF reads as 'not set' and is refused; 0 is allowed.  Returns
    {'node_id', 'serial', 'serial_set', 'written'}."""
    reporter = _reporter(reporter)
    node = session.add_node(node_id)
    if value is None:
        current = _read_serial(node)
        return dict(node_id=node_id, serial=current,
                    serial_set=serial_set(current), written=False)
    if not 0 <= value < SERIAL_UNSET:
        raise OperationError('serial must be 0..4294967294 (0xFFFFFFFF '
                             'means not set), not {}'.format(value))
    data = value.to_bytes(4, 'little')
    keyed = firmware.serial_key(node)
    reporter.status('Writing serial {} to node {}...'.format(value, node_id))
    try:
        if keyed:
            node.sdo.download(0x1018, 4, SERIAL_KEY.to_bytes(4, 'little'))
        node.sdo.download(0x1018, 4, data)
    except Exception as exc:
        if keyed or getattr(exc, 'code', None) != 0x06010002:
            raise
        # Locked after all (a build the version does not say has the key).
        node.sdo.download(0x1018, 4, SERIAL_KEY.to_bytes(4, 'little'))
        node.sdo.download(0x1018, 4, data)
    back = _read_serial(node)
    if back != value:
        raise OperationError('node {} reads serial {} back, not {}'.format(
            node_id, back, value))
    nvsave.save_comm(node)
    reporter.note('Node {}: serial {} saved'.format(node_id, value))
    return dict(node_id=node_id, serial=back, serial_set=True, written=True)


def version(session, node_id):
    """{'node_id', 'firmware', 'githash'}: 0x100A and 0x3003 (None on 4.3.x),
    nothing else read and no reboot."""
    node = session.add_node(node_id)
    firmware.forget(node)
    return dict(node_id=node_id, **nvjson.identity(node))


def nv_save(session, node_id, path, reporter=None):
    """Every NV row of *node_id* to the JSON file *path* (p4core.nvjson)."""
    node = session.add_node(node_id)
    firmware.forget(node)
    return nvjson.save(node, path, _reporter(reporter))


def nv_restore(session, node_id, path, reporter=None, force=False):
    """*path* (nv_save) back to *node_id*: write, Save.All, reboot, verify.
    Returns dict(written, failed, differ)."""
    node = session.add_node(node_id)
    firmware.forget(node)

    def reboot():
        session.reset_node(node_id)
        return session.add_node(node_id)
    try:
        return nvjson.restore(node, path, reboot, _reporter(reporter), force=force)
    except nvjson.NvError as exc:
        raise OperationError(str(exc)) from exc


def _wait_for_application(session, node_id, reporter, timeout=None):
    """Poll 0x1000 until the application answers again, with the EDS back."""
    timeout = timeout or session.REBOOT_TIMEOUT_S
    reporter.sleep(session.BOOT_S)
    session._forget(node_id)
    node = session.add_node(node_id)
    deadline = time.monotonic() + timeout
    while True:
        try:
            node.sdo.upload(0x1000, 0)
            return node
        except Exception as exc:
            if time.monotonic() > deadline:
                raise OperationError('node {} did not come back: {}'.format(
                    node_id, exc)) from exc
            reporter.sleep(0.2)


# ---------------------------------------------------------------------------
# Firmware
# ---------------------------------------------------------------------------
def flash(session, node_id, path, reporter=None):
    """Program *path* into *node_id* on the session's bus.

    Refuses GOLDEN images: those are for SWD programming only.  Returns the
    new application version.  Raises OperationError on failure.  When
    *node_id* was the selected node it is selected again.
    """
    reporter = _reporter(reporter)
    if 'golden' in os.path.basename(path).lower():
        raise OperationError('refusing to flash a GOLDEN image over CAN: {}'
                             .format(path))
    reselect = session.node is not None and session.node.id == node_id
    if reselect:
        session.set_sync_rate(0)
    result = _flash.flash(session.network, node_id, path, reporter)
    if result != _flash.FlashResult.SUCCESS:
        _forget_quietly(session, node_id)
        raise OperationError('flash failed: {}'.format(_flash.describe(result)))
    _wait_for_application(session, node_id, reporter)
    if reselect:
        session.select_node(node_id)
    version = session.read_version(node_id)
    reporter.note('Node {} running {}'.format(node_id, version))
    return version


def _forget_quietly(session, node_id):
    try:
        session._forget(node_id)
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Configuration CSVs
# ---------------------------------------------------------------------------
def load_config(session, node_id, path, reporter=None, save=True,
                reboot=True, force=False):
    """Download the config CSV at *path* to *node_id*, then (by default)
    Save.All and reboot, because much of the configuration is latched at
    boot.  A save reboots first as well, so that it stores NV and the file, not
    the PDO map the tools run with.  Returns config_csv's ApplyResult; raises config_csv.ConfigError
    for an invalid file (unless *force*)."""
    reporter = _reporter(reporter)
    if save:
        reporter.status('Rebooting...')
        node = session.reset_node(node_id, reselect=False)
    else:
        node = session.add_node(node_id)
    reporter.status('Loading {} into node {}...'.format(
        os.path.basename(path), node_id))
    result = config_csv.load(node, path, node_id, reporter, force=force)
    reporter.note('{} value(s) written, {} error(s)'.format(
        result.written, len(result.errors)))
    if save:
        reporter.status('Saving to NVM...')
        session.save_all(node)
    if reboot:
        reporter.status('Rebooting...')
        node = session.reset_node(node_id)
        if save and result.after_reboot:
            # The encoder source changed at this boot: its filter now takes.
            if config_csv.apply_after_reboot(node, result, reporter):
                reporter.status('Saving to NVM...')
                session.save_all(node)
                reporter.status('Rebooting...')
                session.reset_node(node_id)
    return result


def export_config(session, node_id, template, output, reporter=None):
    """Write *output*: *template* filled with *node_id*'s current values."""
    reporter = _reporter(reporter)
    node = session.add_node(node_id)
    reporter.status('Reading node {} into {}...'.format(node_id, output))
    count = config_csv.build_from_template(node, template, output, reporter)
    reporter.note('{} value(s) written to {}'.format(count, output))
    return count


# ---------------------------------------------------------------------------
# Wipe NVM
# ---------------------------------------------------------------------------
RESTORE_SIGNATURE = 0x64616F6C     # "load"
#: What a wipe must leave as it was: product code, serial, node ID.
WIPE_KEEPS = tuple((0x1018, sub) for sub in range(1, 7)) + ((0x21B0, 0),)

WipeResult = collections.namedtuple('WipeResult', 'backup template loaded ok')


def _nv_command(node, index, sub, signature):
    """0x1011 restore: PRE-OP only on 5.0.7+ (nvsave.in_pre_op), and a reboot
    follows, so the node is not started again."""
    timeout = node.sdo.RESPONSE_TIMEOUT
    node.sdo.RESPONSE_TIMEOUT = max(timeout, 1.0)
    try:
        nvsave.in_pre_op(node, lambda: node.sdo.download(
            index, sub, signature.to_bytes(4, 'little')), restore=False)
    finally:
        node.sdo.RESPONSE_TIMEOUT = timeout


def default_wipe_backup(node_id, ext='.csv'):
    return os.path.join(
        os.path.expanduser('~'), 'p4-nvm-backups', 'node{}-{}{}'.format(
            node_id, datetime.datetime.now().strftime('%Y%m%d-%H%M%S'), ext))


def wipe_node(node, reboot, reporter=None, backup=None, template=True,
              legacy=False):
    """Start *node* over for a new motor: back its configuration up to a
    CSV, erase every NV row but communication and identity (0x1000-0x1FFF),
    the node ID and the CAN termination (0x1011,3 and 5), reboot, then load, save
    and reboot into the model's blank template, without which the drive
    faults on Gainfactor 0.  *reboot* resets the puck, waits for it and
    returns its node.  Returns a WipeResult; raises OperationError, with
    nothing erased, when the firmware lacks 0x1011,5, the drive is enabled,
    the model has no template (and *template* is asked for) or the backup
    fails.  Without a template the backup is an NV JSON (nvjson.save).

    *template* False leaves the blank template out, for a caller that loads
    its own CSV next (the drive cannot be enabled until it has).  *legacy*
    lets 4.3.x, which has no 0x1011,5, through: there the rows are written
    their defaults instead (nvjson.legacy_wipe), the backup is an NV JSON
    (nvjson.save) and no template is loaded (the templates are 5.0's).

    The board's calibration goes too, so run Identify and Refine afterwards.
    The CSV does not hold it, nor the cogging table: a wipe is not undone by
    loading the backup.
    """
    reporter = _reporter(reporter)
    node_id = node.id
    fw = firmware.detect(node)
    by_defaults = legacy and fw.legacy and not fw.has('nvm_wipe')
    if not fw.has('nvm_wipe') and not by_defaults:
        raise OperationError(
            'firmware {} cannot wipe NVM (no 0x1011,5): update it first'.format(
                fw.text))
    if int.from_bytes(node.sdo.upload(0x6041, 0)[:2], 'little') & 0x0004:
        raise OperationError('node {} is enabled: disable it first'.format(node_id))
    blank = None
    if not by_defaults:
        try:
            blank = config_csv.template_for(node)     # the backup's layout too
        except ValueError as exc:
            # Only the template load needs one: without it the backup is
            # an NV JSON, as on 4.3.x.
            if template:
                raise OperationError('{}: nothing erased'.format(exc)) from exc
    template = blank if template else None
    before = {key: node.sdo.upload(*key) for key in WIPE_KEEPS}

    as_json = blank is None
    if backup and as_json and not backup.endswith('.json'):
        backup = os.path.splitext(backup)[0] + '.json'
    backup = backup or default_wipe_backup(node_id, '.json' if as_json else '.csv')
    os.makedirs(os.path.dirname(os.path.abspath(backup)), exist_ok=True)
    reporter.status('Backing node {} up to {}...'.format(node_id, backup))
    if as_json:
        nvjson.save(node, backup)
    else:
        config_csv.build_from_template(node, blank, backup, reporter)
    reporter.note('Backup: ' + backup)

    if by_defaults:
        reporter.status('Erasing NVM (4.3.x: writing the defaults)...')
        wiped = nvjson.legacy_wipe(node, reboot, reporter)
        node = wiped['node']
        erased_ok = not wiped['failed']
    else:
        reporter.status('Erasing NVM...')
        for sub in (3, 5):                 # device profile, manufacturer
            _nv_command(node, 0x1011, sub, RESTORE_SIGNATURE)
            reporter.sleep(1.0)            # STM32 commits from its main loop
        reporter.status('Rebooting...')
        node = reboot()
        erased_ok = True

    loaded = None
    if template:
        reporter.status('Loading {}...'.format(os.path.basename(template)))
        loaded = config_csv.load(node, template, node_id, reporter,
                                 keep=config_csv.application_row)
        reporter.note('{} value(s) written, {} error(s)'.format(
            loaded.written, len(loaded.errors)))
        reporter.status('Saving to NVM...')
        nvsave.save_settings(node)
        reporter.sleep(1.0)
        reporter.status('Rebooting...')
        node = reboot()
        if loaded.after_reboot and config_csv.apply_after_reboot(node, loaded, reporter):
            reporter.status('Saving to NVM...')
            nvsave.save_settings(node)
            reporter.sleep(1.0)
            reporter.status('Rebooting...')
            node = reboot()

    changed = [key for key, value in before.items()
               if node.sdo.upload(*key) != value]
    for index, sub in changed:
        reporter.warn('0x{:04X},{} changed in the wipe'.format(index, sub))
    if template:
        nominal = int.from_bytes(node.sdo.upload(0x3001, 9)[:2], 'little') / 10.0
        bus = _calibrate.read_bus_v(node)
        if bus is not None and abs(bus - nominal) > 0.2 * nominal:
            reporter.warn('Bus is {:.1f} V, the template\'s nominal {:.1f} V: set '
                          '0x3001,9 before Identify'.format(bus, nominal))
        reporter.warn('Template currents loaded: write this motor\'s ratings to '
                      '0x3011,8 and 0x3011,9 before Identify')
    else:
        reporter.warn('No template loaded: load the configuration CSV next; '
                      'the drive cannot be enabled until it is')
    ok = erased_ok and (loaded is None or loaded.ok) and not changed
    return WipeResult(backup, template, loaded, ok)


def wipe_nvm(session, node_id, reporter=None, backup=None, template=True,
             legacy=False):
    """wipe_node() through a Session: see there."""
    def reboot():
        session.reset_node(node_id)
        return session.add_node(node_id)
    return wipe_node(session.add_node(node_id), reboot, reporter, backup,
                     template=template, legacy=legacy)


# ---------------------------------------------------------------------------
# Node ID
# ---------------------------------------------------------------------------
#: set_id(pdo_ids=...): which PDO COB-IDs follow the node.  'follow' moves
#: those keyed to the old node; 'predefined' also those keyed to node 127,
#: where factory configuration ran (FM&M W5), and any other PDO still on its
#: own predefined function code (base | some node: a stale node ID's).
#: Cross-links (another function code) stay in either mode.
PDO_ID_MODES = ('follow', 'predefined')
FACTORY_ID = 127


def _pdo_from_ids(old_id, pdo_ids):
    if pdo_ids not in PDO_ID_MODES:
        raise OperationError('pdo_ids must be one of {}, not {!r}'.format(
            ', '.join(PDO_ID_MODES), pdo_ids))
    return {old_id, FACTORY_ID} if pdo_ids == 'predefined' else {old_id}


def pdo_id_changes(session, node_id, new_id=None, pdo_ids='predefined'):
    """What set_id(node_id, new_id, pdo_ids=...) would write to the PDO
    COB-IDs, read-only: [(index, current, target)].  For the question
    before a set-id; config_csv.describe_cob_id_change() words each."""
    require_on_bus(session, node_id)
    new_id = node_id if new_id is None else new_id
    return config_csv.pdo_cob_id_changes(
        session.add_node(node_id), new_id, _pdo_from_ids(node_id, pdo_ids),
        predefined=pdo_ids == 'predefined')


def set_id(session, old_id, new_id, reporter=None, pdo_ids='follow'):
    """Move a puck from *old_id* to *new_id*.

    NetCfg self-persists and takes effect at the next boot, so: write it,
    NMT-reset, wait for the puck on the new ID, then move the PDO COB-IDs
    keyed to the old node (4.3.x leaves them; 5.x moves its old predefined
    ones itself) and save them.  pdo_ids='predefined' also moves those keyed
    to node 127 or still on their own predefined function code (see
    PDO_ID_MODES), and with new_id == old_id does only that, without a reboot.
    Returns True when the COB-IDs verified.
    """
    reporter = _reporter(reporter)
    if not 1 <= new_id <= 127:
        raise OperationError('node ID must be 1..127, not {}'.format(new_id))
    from_ids = _pdo_from_ids(old_id, pdo_ids)
    if new_id == old_id:
        if pdo_ids == 'follow':
            reporter.note('Node {} already has that ID'.format(old_id))
            return True
        require_on_bus(session, old_id)
        return _remap_pdo_ids(session.add_node(old_id), old_id, from_ids,
                              reporter, pdo_ids == 'predefined')
    require_on_bus(session, old_id)
    if new_id in session.found_ids or session.probe(new_id):
        raise OperationError('node ID {} is already in use'.format(new_id))
    was_selected = session.node is not None and session.node.id == old_id
    if was_selected:
        session.set_sync_rate(0)
    node = session.add_node(old_id)
    reporter.status('Setting node ID {} -> {}...'.format(old_id, new_id))
    # An NV write: PRE-OP only on 5.0.7+; the reset below ends the state anyway
    nvsave.in_pre_op(node, lambda: setattr(node.sdo['NetCfg'], 'raw', new_id),
                     restore=False)
    session.send_nmt(0x81, old_id)
    _forget_quietly(session, old_id)
    if was_selected:
        session.node = None
    new_node = _wait_for_application(session, new_id, reporter)
    if session.found_ids:               # the last scan's list, kept current
        session.found_ids = sorted(
            set(session.found_ids) - {old_id} | {new_id})
    reporter.note('Node {} is now node {}'.format(old_id, new_id))
    ok = _remap_pdo_ids(new_node, new_id, from_ids, reporter,
                        pdo_ids == 'predefined')
    if was_selected:
        session.select_node(new_id)
    return ok


def _remap_pdo_ids(node, new_id, from_ids, reporter, predefined=False):
    def log(text):         # each move at -v (the CLI lists them first)
        (reporter.warn if 'remap' in text else reporter.detail)(text.strip())
    ok, results = config_csv.remap_pdo_cob_ids(
        node, new_id, from_ids=from_ids, save=True, verify=True, log=log,
        predefined=predefined)
    if not results and ok:
        reporter.note('PDO COB-IDs: nothing to move')
    elif ok:
        reporter.note('PDO COB-IDs moved to node {} and saved'.format(new_id))
    else:
        reporter.warn('The PDO COB-IDs did not all verify: load the '
                      'configuration to repair them')
    return ok


def reset(session, node_id, reporter=None):
    reporter = _reporter(reporter)
    reporter.status('Resetting node {}...'.format(node_id))
    return session.reset_node(node_id)


# ---------------------------------------------------------------------------
# Calibration
# ---------------------------------------------------------------------------
def calibrate(session, node_id, steps=None, reporter=None):
    """Current-sense and encoder calibration (p4core.calibrate).  The motor
    turns.  Returns {step: result}."""
    reporter = _reporter(reporter)
    node = session.add_node(node_id)
    return _calibrate.calibrate_all(node, reporter, steps)
