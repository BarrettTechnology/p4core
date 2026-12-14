"""config_csv.py — P4 configuration CSVs: load onto a puck, build from one.

The format is the CANopen File Player's (docs/CANopenFilePlayerManual.pdf):
six columns, ``comment, command, index, subindex, datatype, data``.  A row
with an index and subindex is an SDO download; a row with a command is one
of COMMAND below; ``#`` starts a comment line.  ``$ID`` in the data column
is replaced by the node ID, and the data may be an expression
(``0x200 | $ID``).

Replaces canopen_runner.py (all three apps had a copy) and pucktuner's
pandas-based configtest.build_csv:

  parse(lines)                 rows, pure
  validate(rows, node_id, od)  (errors, warnings), pure
  apply(node, rows, ...)       download to a node; returns an ApplyResult
  load(node, path, ...)        parse + validate + apply
  build_from_template(node, template, out)
                               read the puck's values into a copy of a template
  template_for(node)           the shipped blank template for the puck's model
  export_node(node, output)    build_from_template with that template
  set_entry(path, index, sub, datatype, value)
                               change one value in a CSV file in place
  write_table / read_table     the apps' two-column (name, value) exports:
                               gains, PMSM parameters, limits
  remap_pdo_cob_ids(node, new_id, old_id)
                               the PDO part of a node-ID change
  pdo_cob_id_changes(node, new_id, from_ids)
                               what a remap would write, read-only
"""

import ast
import csv
import datetime
import operator as op
import struct
import time

from canopen.sdo.exceptions import SdoAbortedError, SdoCommunicationError

from . import nvsave
from .reporter import Reporter


COMMANDS = (
    'FILE_INFO', 'FILE_VERSION', 'SETTING_NODE_ID', 'SETTING_NODE_ID_ADD',
    'SETTING_B2B_TIMEOUT', 'SETTING_RETRIES', 'SETTING_SDO_TIMEOUT',
    'CONTROL_PAUSE', 'CONTROL_WAIT_FOR', 'CONTROL_NMT', 'CONTROL_LSSM',
    'CONTROL_SDO_READ', 'CONTROL_SDO_BUFFER')

#: The datatype each command must carry.
COMMAND_TYPES = {
    'FILE_INFO': 'STRING', 'FILE_VERSION': 'STRING',
    'SETTING_B2B_TIMEOUT': 'UNSIGNED16', 'SETTING_NODE_ID': 'UNSIGNED8',
    'SETTING_NODE_ID_ADD': 'INTEGER8', 'SETTING_RETRIES': 'UNSIGNED8',
    'SETTING_SDO_TIMEOUT': 'UNSIGNED16', 'CONTROL_PAUSE': 'UNSIGNED16',
    'CONTROL_WAIT_FOR': 'UNSIGNED8', 'CONTROL_SDO_READ': 'UNSIGNED8',
    'CONTROL_NMT': 'UNSIGNED16', 'CONTROL_LSSM': 'LSSMASTERRECORD',
}

#: Accepted, but not carried out (as in canopen_runner).  CONTROL_NMT in
#: particular is logged and skipped: the templates' "Reset node" row would
#: otherwise reboot the puck halfway through its own configuration.
UNIMPLEMENTED_COMMANDS = ('CONTROL_WAIT_FOR', 'CONTROL_LSSM',
                          'CONTROL_SDO_READ', 'CONTROL_SDO_BUFFER')

DATATYPES = (
    'UNSIGNED8', 'INTEGER8', 'INTEGER16', 'INTEGER32', 'UNSIGNED16',
    'UNSIGNED24', 'UNSIGNED32', 'UNSIGNED40', 'UNSIGNED48', 'UNSIGNED56',
    'UNSIGNED64', 'REAL32', 'STRING', 'DOMAIN', 'LSSMASTERRECORD')

#: Error and warning codes, with canopen_runner's numbers.
MESSAGES = {
    1: 'Invalid line format - invalid number of tokens (6 expected)',
    2: 'No command specified and either index or subindex is empty',
    3: 'Specified command not recognized',
    4: 'Command specified and either index or subindex is nonempty',
    5: 'Index or subindex not a valid number',
    6: 'Invalid datatype specified',
    8: 'Datatype does not match expected datatype for the given command',
    9: 'No SDO response',
    10: ('Data overflow, data not valid for given datatype, or use of $ID '
         'without specifying a desired ID'),
    11: ('Key not found, specified index/subindex pair not found in EDS '
         'object dictionary'),
    12: 'Datatype not implemented',
    13: 'Command not implemented',
}

#: The node-ID object; a download to it changes the ID under the transfer,
#: so its missing response is expected.
NODE_ID_OBJECT = (0x21B0, 0)

#: The user polarity was a +-1 sign at 0x3013,3 until firmware stm32 8a366c6
#: replaced it with 0x607E (DS402: 0x00, or 0xC0 to invert).  An older CSV's
#: 0x3013,3 row still loads: a drive that refuses it gets the same direction
#: written to 0x607E instead.
LEGACY_POLARITY = (0x3013, 3)
POLARITY = (0x607E, 0)

#: Kt became a REAL32 at 0x3011,14 (mNm/A rms) with stm32 c330a51; older
#: firmware has only the U16 0x3011,4 in whole mNm/A.  A ,14 row loads onto
#: that firmware rounded into ,4, and export reads ,4 for it there.
KT = (0x3011, 14)
KT_U16 = (0x3011, 4)

#: The encoder's hardware filter.  From stm32 f226b61 the STM32 identifies its
#: sensor at boot (0x3013,12: 1 MA736, 2 MA735) and refuses the other chip's
#: values -- a P4-42 CSV written for an MA736 (0x90, 0xA0) on a P4-42 with an
#: MA735.  That is a note, not an error: the sensor keeps its own setting.
ENC_FILTER = (0x3013, 6)
ENC_CHIP = (0x3013, 12)
#: K64 with an external motor sensor (0x3033,1 = 1) reports it here too: 3
#: an MA900B (stm32 52b4985).
ENC_CHIPS = {1: 'MA736', 2: 'MA735', 3: 'MA900B'}
#: The motor sensor source (K64): 0 on-board, 1 external.  Read at boot, as is
#: the chip 0x3013,6 is checked against, so a CSV that changes the source has
#: its filter refused (the boot's chip) and written again after the reboot
#: (apply_after_reboot): an ECX CSV's MA900B 0x90 against an on-board MA735.
ENC_SOURCE = (0x3033, 1)

#: Board calibration -- the per-actuator calibration (p4sysid.plans.ACTUATOR):
#: the current-sense bias, gain, slope and drive-on offset, electrical zero
#: and winding polarity, the encoder runout table and the cogging
#: feed-forward.  A CSV configures the communication and the motor (one CSV
#: for a manufacturing batch), never these: they belong to one actuator and
#: are measured on it, so the templates carry none and export writes none.
#: apply() skips any an older CSV still has -- loaded onto another puck they
#: would replace its calibration with someone else's, or from a blank
#: template zero its Gainfactor, which reads every current as 0.
BOARD_CALIBRATION = frozenset(
    [(0x3008, s) for s in (3, 6, 7, 8)] + [(0x3009, s) for s in (3, 6, 7, 8)] +
    [(0x3011, 1), (0x3011, 2)] + [(0x3027, s) for s in range(1, 10)] +
    [(0x302E, s) for s in range(1, 16)] +
    [(0x3033, 11), (0x3033, 16), (0x3033, 17)])

#: Rows a template carries that older firmware does not have: the Coulomb
#: friction feed-forward and the settle ki (stm32 e1b0a4e / cfaea4d), and the
#: drag fit's Tc and B (stm32 898910f), and the velocity observer's corner and
#: torque ff (stm32 2e0a661).  Loaded
#: onto such firmware, the drive's "no such object" is a note, not an error;
#: exported from it, the template's value (0, off) is kept.
#: The external and output-side encoders and the A/B cross-check (0x3033,
#: 0x3036,5; stm32 encoder plan steps 4-6) are K64-only: only the
#: K64 templates (MODEL_MCU) carry them, and older K64 firmware answers
#: "no object" for them.
#: The output zero and travel arc (0x3033,11/16/17) are not among them: they
#: are where the sensor was mounted on one actuator (BOARD_CALIBRATION).
K64_ROWS = frozenset([(0x3033, s) for s in (1, 2, 3, 4, 5, 12, 13, 14, 15)] +
                     [(0x3036, 5)])
OPTIONAL_ROWS = frozenset([(0x2381, 3), (0x2381, 4),
                           (0x3011, 17), (0x3011, 18),
                           (0x3013, 14), (0x3013, 15)]) | K64_ROWS
#: SDO aborts that mean the object or sub-index does not exist.
NO_OBJECT_ABORTS = frozenset([0x06020000, 0x06090011])


#: Torque per-mille changed base with stm32 ecdc33c: from a writable 0x6076
#: the host chose (a "max torque", often Kt x i_peak / sqrt2) to the rated
#: torque Kt x i_cont / sqrt2 the drive derives (0x6075 rated current, 0x6076
#: read-only).  On that firmware a CSV's 0x6076 row is not written; it says
#: what the CSV's torque-unit rows were per-mille OF, and they are rescaled by
#: its value / the rated torque this CSV's Kt and i_cont give -- the same
#: conversion the firmware runs at boot on NV gains (0x2386,5).  A CSV
#: exported from such firmware carries the derived 0x6076: factor 1.
RATED_CURRENT = (0x6075, 0)
RATED_TORQUE = (0x6076, 0)
I_CONT = (0x3011, 8)
TORQUE_UNIT_ROWS = frozenset([(0x2381, 1), (0x2381, 2), (0x2381, 3), (0x2381, 4),
                              (0x2383, 1), (0x2383, 2), (0x6087, 0)])


#: Which firmware line a CSV was written for (p4core.firmware).  A 4.3.x CSV
#: has the 0x3013,3 polarity row; a 4.5.0 one has rows 4.3.x lacks.
CURRENT_LINE_ROWS = frozenset([POLARITY, (0x3011, 12), (0x3011, 13), KT,
                               (0x3001, 12), (0x3001, 13)])
#: A 4.3.x CSV loaded onto 4.5.0: Rt and Lt (line-to-line) change from
#: 0.01 ohm / 0.01 mH to mOhm / uH, x10 each.
LEGACY_X10_ROWS = frozenset([(0x3011, 5), (0x3011, 6)])
#: ... and rows whose meaning changed with no conversion, so they are not
#: written: 0x3013,5 was a lag factor (now a latency trim in us, whose
#: default the old CSV's 0 would override) and 0x3024,4 a velocity gain
#: factor in 0.01 (now the velocity bandwidth in 0.1 Hz, a tuning target).
LEGACY_DROPPED_ROWS = {(0x3013, 5): 'the encoder lag factor (4.5.0: latency trim in us; '
                                    'the firmware default stays)',
                       (0x3024, 4): 'the velocity gain factor (4.5.0: velocity '
                                    'bandwidth in 0.1 Hz; left to tuning)'}


def _key(row):
    try:
        return int(row.index, 0), int(row.subindex, 0)
    except (TypeError, ValueError):
        return None


def csv_line(rows):
    """'4.5' for a CSV written for firmware 4.4.0+, '4.3' for a 4.3.x CSV,
    None when its rows do not say."""
    keys = {_key(r) for r in rows if r.kind == 'entry' and not r.command}
    if keys & CURRENT_LINE_ROWS:
        return '4.5'
    if LEGACY_POLARITY in keys:
        return '4.3'
    return None


def _legacy_x10(row, node_id):
    value = encode(row.datatype, row.data, node_id)[1] * 10
    width = 4 if row.datatype in ('UNSIGNED32', 'INTEGER32') else 2
    value = int(min(max(value, 0), (1 << (8 * width)) - 1))
    return value.to_bytes(width, 'little'), value


def torque_unit_factor(node, rows, node_id=None):
    """(factor, why) to rescale TORQUE_UNIT_ROWS for this drive, or (None,
    why): None when the drive is older firmware (0x6076 is still the base),
    the CSV has no nonzero 0x6076, or Kt/i_cont are unknown."""
    try:
        node.sdo.upload(*RATED_CURRENT)
    except SdoAbortedError:
        return None, 'older firmware: 0x6076 is written as the base'
    vals = {}
    for r in rows:
        k = _key(r) if r.kind == 'entry' and not r.command else None
        if k in (RATED_TORQUE, KT, KT_U16, I_CONT):
            try:
                vals[k] = encode(r.datatype, r.data, node_id)[1]
            except (ValueError, IndexError):
                pass
    old = vals.get(RATED_TORQUE)
    if not old:
        return None, 'no RatedTorque row'
    kt = vals.get(KT, vals.get(KT_U16))
    if kt is None:
        try:
            kt = struct.unpack('<f', bytes(node.sdo.upload(*KT))[:4])[0]
        except SdoAbortedError:
            kt = int.from_bytes(bytes(node.sdo.upload(*KT_U16))[:2], 'little')
    i_cont = vals.get(I_CONT)
    if i_cont is None:
        i_cont = int.from_bytes(bytes(node.sdo.upload(*I_CONT))[:2], 'little')
    if not (kt and kt > 0 and i_cont and 0 < i_cont < 0xFFFF):
        return None, 'Kt {} / i_cont {} unknown: torque rows left as they are'.format(kt, i_cont)
    rated = float(kt) * i_cont * 1e-3 / 2.0 ** 0.5
    return float(old) / rated, 'RatedTorque {} mNm in the CSV, rated torque {:.2f} mNm ' \
        '(Kt {:.4g} x i_cont {} mA / sqrt2)'.format(old, rated, float(kt), i_cont)


def _scaled(row, factor, node_id):
    """(bytes, value) for a TORQUE_UNIT_ROWS row times *factor*."""
    value = encode(row.datatype, row.data, node_id)[1] * factor
    if row.datatype == 'REAL32':
        return struct.pack('<f', value), value
    value = int(round(min(max(value, 0), 0xFFFFFFFF)))
    return value.to_bytes(4, 'little'), value


def legacy_polarity_data(data):
    """0x607E's byte for a 0x3013,3 sign: 0xC0 for -1, else 0x00."""
    return bytes([0xC0 if data[:1] == b'\xff' else 0x00])


class Row:
    """One CSV line.  ``kind`` is 'comment', 'blank' or 'entry'."""

    __slots__ = ('line', 'kind', 'fields', 'text')

    def __init__(self, line, kind, fields=(), text=''):
        self.line = line
        self.kind = kind
        self.fields = list(fields)
        self.text = text

    @property
    def comment(self):
        return self.fields[0].strip() if self.fields else ''

    @property
    def command(self):
        return self.fields[1].strip()

    @property
    def index(self):
        return self.fields[2].strip()

    @property
    def subindex(self):
        return self.fields[3].strip()

    @property
    def datatype(self):
        return self.fields[4].strip()

    @property
    def data(self):
        return self.fields[5].strip()


def parse(lines):
    """Rows from an iterable of text lines (a file object works)."""
    rows = []
    for number, text in enumerate(lines, 1):
        text = text.rstrip('\r\n')
        if not text.strip():
            rows.append(Row(number, 'blank', text=text))
            continue
        fields = next(csv.reader([text]))
        if not fields or not ''.join(fields).strip():
            rows.append(Row(number, 'blank', text=text))
        elif fields[0].lstrip().startswith('#'):
            rows.append(Row(number, 'comment', fields, text))
        else:
            rows.append(Row(number, 'entry', fields, text))
    return rows


def read(path):
    with open(path, newline='') as f:
        return parse(f)


def file_version(rows):
    """The FILE_VERSION row's data, or None."""
    for row in rows:
        if row.kind == 'entry' and len(row.fields) == 6 \
                and row.command == 'FILE_VERSION':
            return row.data
    return None


# ---------------------------------------------------------------------------
# Values
# ---------------------------------------------------------------------------
_OPERATORS = {
    ast.Add: op.add, ast.Sub: op.sub, ast.Mult: op.mul, ast.Div: op.truediv,
    ast.Pow: op.pow, ast.USub: op.neg, ast.UAdd: op.pos, ast.BitXor: op.xor,
    ast.BitAnd: op.and_, ast.BitOr: op.or_, ast.Invert: op.inv,
    ast.LShift: op.lshift, ast.RShift: op.rshift, ast.Eq: op.eq,
    ast.Lt: op.lt, ast.Gt: op.gt, ast.LtE: op.le, ast.GtE: op.ge,
    ast.NotEq: op.ne}


def _eval(node):
    """Evaluate a numeric expression tree: constants and operators only."""
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
        return node.value
    if isinstance(node, ast.BinOp):
        return _OPERATORS[type(node.op)](_eval(node.left), _eval(node.right))
    if isinstance(node, ast.UnaryOp):
        return _OPERATORS[type(node.op)](_eval(node.operand))
    if isinstance(node, ast.Compare):
        return 1 if _OPERATORS[type(node.ops[0])](
            _eval(node.left), _eval(node.comparators[0])) else 0
    raise TypeError('not a numeric expression')


def evaluate(expr, node_id=None):
    """The value of a data-column expression, with $ID substituted."""
    if '$ID' in expr:
        if node_id is None:
            raise ValueError('$ID used but no node ID given')
        expr = expr.replace('$ID', str(node_id))
    return _eval(ast.parse(expr, mode='eval').body)


def is_integer_type(datatype):
    return datatype.startswith('UNSIGNED') or datatype.startswith('INTEGER')


def encode(datatype, data, node_id=None):
    """(bytes or str, value) for a data column, or raise ValueError."""
    if not (is_integer_type(datatype) or datatype == 'REAL32'):
        if '$ID' in data:
            if node_id is None:
                raise ValueError('$ID used but no node ID given')
            data = data.replace('$ID', str(node_id))
        return data, None
    try:
        value = evaluate(data, node_id)
    except (SyntaxError, TypeError, KeyError, ZeroDivisionError) as exc:
        raise ValueError('bad value {!r}: {}'.format(data, exc)) from exc
    if datatype == 'REAL32':
        # 0x... in a REAL32 cell is ambiguous: as a number it is ~1e9, as float
        # bits a small gain. 2026-11-19 a velocity Kp of 0x3c71d65c loaded as
        # 1.01e9 and drove the motor between +-peak current. Refuse it.
        if str(data).strip().lower().lstrip('+-').startswith('0x'):
            raise ValueError('{} is hex in a REAL32 cell; write the decimal value'.format(data))
        try:
            return struct.pack('<f', float(value)), value
        except (OverflowError, ValueError) as exc:
            raise ValueError('{} does not fit REAL32'.format(data)) from exc
    if isinstance(value, float):
        if not value.is_integer():
            raise ValueError('{} is not an integer'.format(data))
        value = int(value)
    signed = datatype.startswith('INTEGER')
    width = int(datatype[len('INTEGER' if signed else 'UNSIGNED'):]) // 8
    try:
        return value.to_bytes(width, 'little', signed=signed), value
    except OverflowError as exc:
        raise ValueError('{} does not fit {}'.format(value, datatype)) from exc


def decode(datatype, raw):
    """A value uploaded from the puck, as a Python number."""
    if datatype == 'REAL32':
        return struct.unpack('<f', raw[:4])[0]
    return int.from_bytes(raw, 'little', signed=datatype.startswith('INTEGER'))


def format_real32(value):
    """A float32 as the fewest significant digits (6 to 9, usually 7) that
    read back to the same 32 bits: 0.13842642, not 0.13842642307281494."""
    value = float(value)
    bits = struct.pack('<f', value)
    for digits in range(6, 10):
        text = '{:.{}g}'.format(value, digits)
        if struct.pack('<f', float(text)) == bits:
            return text
    return repr(value)


def _int(text):
    try:
        return int(text, 0)
    except (TypeError, ValueError):
        return None


# ---------------------------------------------------------------------------
# Validate
# ---------------------------------------------------------------------------
def validate(rows, node_id=None, od=None):
    """(errors, warnings): lists of (line, code) — MESSAGES has the text.

    *od* (a canopen ObjectDictionary) turns an index missing from it into a
    warning, as canopen_runner did.
    """
    errors, warnings = [], []
    for row in rows:
        if row.kind != 'entry':
            continue
        if len(row.fields) != 6:
            errors.append((row.line, 1))
            continue
        command, index, sub = row.command, row.index, row.subindex
        datatype = row.datatype
        if command == '':
            if index == '' or sub == '':
                errors.append((row.line, 2))
                continue
            a, b = _int(index), _int(sub)
            if a is None or b is None:
                errors.append((row.line, 5))
                continue
            if od is not None and (a, b) != LEGACY_POLARITY:
                try:
                    obj = od[a]
                    if b:
                        obj = obj[b]
                except KeyError:
                    warnings.append((row.line, 11))
        else:
            if index != '' or sub != '':
                errors.append((row.line, 4))
                continue
            if command not in COMMANDS:
                errors.append((row.line, 3))
                continue
        if datatype not in DATATYPES:
            errors.append((row.line, 6))
            continue
        want = COMMAND_TYPES.get(command)
        if want and datatype != want:
            errors.append((row.line, 8))
            continue
        try:
            encode(datatype, row.data, node_id)
        except ValueError:
            errors.append((row.line, 10))
            continue
        if datatype in ('LSSMASTERRECORD', 'DOMAIN'):
            warnings.append((row.line, 12))
        if command in UNIMPLEMENTED_COMMANDS:
            warnings.append((row.line, 13))
    return errors, warnings


def describe(issues):
    """'line N: message' strings for validate()'s lists."""
    return ['line {}: {}'.format(line, MESSAGES.get(code, 'Unknown error'))
            for line, code in issues]


# ---------------------------------------------------------------------------
# Apply
# ---------------------------------------------------------------------------
class ApplyResult:
    def __init__(self):
        self.written = 0
        self.errors = []        # 'line N: ...' strings
        #: (index, sub, data, where, value) refused now that only take after a
        #: reboot: apply_after_reboot() writes them (Save.All after).
        self.after_reboot = []

    @property
    def ok(self):
        return not self.errors

    def __repr__(self):
        return '<ApplyResult written={} errors={}>'.format(
            self.written, len(self.errors))


def apply(node, rows, node_id=None, reporter=None):
    """Download every entry row to *node*.  Returns an ApplyResult.

    BOARD_CALIBRATION rows (an older CSV's) are skipped with one note: the
    board keeps its own calibration.

    Rows should have been validated; one that does not encode is counted as
    an error and skipped.  SETTING_* rows change the SDO pacing and the ID
    used for $ID, as in the File Player.  The SDO timeout and retries are
    put back afterwards.
    """
    reporter = reporter or Reporter()
    result = ApplyResult()
    if node_id is None:
        node_id = node.id
    b2b_s = 0.001
    saved = (node.sdo.RESPONSE_TIMEOUT, getattr(node.sdo, 'MAX_RETRIES', None))
    entries = [r for r in rows if r.kind == 'entry']
    def board_cal(r):
        try:
            return (int(r.index, 0), int(r.subindex, 0)) in BOARD_CALIBRATION
        except (TypeError, ValueError):
            return False
    skipped = [r for r in entries if not r.command and board_cal(r)]
    if skipped:
        entries = [r for r in entries if r not in skipped]
        reporter.note('Kept this board\'s own calibration: {} board '
                      'calibration row(s) skipped (current sense, electrical '
                      'zero, polarity, runout) -- a CSV configures the '
                      'communication and the motor, not the board'.format(
                          len(skipped)))
    from . import firmware
    line = csv_line(entries)
    drive_legacy = firmware.legacy(node)
    if line == '4.5' and drive_legacy:
        result.errors.append(
            'this CSV is for firmware {} (it has rows firmware {} lacks, and '
            'Rt/Lt in mOhm/uH): nothing written -- load a 4.3.x CSV, or update '
            'the firmware first'.format(firmware.RECOMMENDED, firmware.detect(node).text))
        reporter.warn(result.errors[-1])
        return result
    convert = line == '4.3' and not drive_legacy
    if convert:
        reporter.note('This CSV is for firmware 4.3.x: Rt and Lt are converted to '
                      'mOhm/uH (x10); the encoder lag factor and velocity gain '
                      'factor rows are not written')
    source_change = _encoder_source_change(node, entries, node_id)
    factor, why = torque_unit_factor(node, entries, node_id)
    rated_fw = why != 'older firmware: 0x6076 is written as the base'
    if factor is not None:
        reporter.note('Torque units: this firmware\'s per-mille are of the rated '
                      'torque; gains and the torque slope x {:.4f} ({})'.format(factor, why))
    elif rated_fw and why != 'no RatedTorque row':
        reporter.warn('Torque units: ' + why)
    try:
        for n, row in enumerate(entries):
            reporter.progress(100 * n // max(len(entries), 1))
            reporter.check_abort()
            where = 'line {}'.format(row.line)
            try:
                data, value = encode(row.datatype, row.data, node_id)
            except (ValueError, IndexError) as exc:
                result.errors.append('{}: {}'.format(where, exc))
                continue
            command = row.command
            if command == 'FILE_INFO':
                reporter.note('File information: {}'.format(data))
            elif command == 'FILE_VERSION':
                reporter.note('File version: {}'.format(data))
            elif command == 'SETTING_NODE_ID':
                node_id = value
            elif command == 'SETTING_NODE_ID_ADD':
                node_id += value
            elif command == 'SETTING_B2B_TIMEOUT':
                b2b_s = value / 1000.0
            elif command == 'SETTING_SDO_TIMEOUT':
                node.sdo.RESPONSE_TIMEOUT = value / 1000.0
            elif command == 'SETTING_RETRIES':
                # MAX_RETRIES is total attempts, the setting is retries.
                node.sdo.MAX_RETRIES = value + 1
            elif command == 'CONTROL_PAUSE':
                reporter.sleep(value / 1000.0)
            elif command == 'CONTROL_NMT':
                reporter.note('{}: NMT 0x{:04X} skipped ({})'.format(
                    where, value, row.comment))
            elif command in UNIMPLEMENTED_COMMANDS:
                pass
            else:
                index, sub = int(row.index, 0), int(row.subindex, 0)
                if rated_fw and (index, sub) in (RATED_TORQUE, RATED_CURRENT):
                    # derived on this firmware (torque_unit_factor); writable since
                    # stage 3, but as aliases of Kt and i_cont, which the CSV sets
                    continue
                if factor is not None and (index, sub) in TORQUE_UNIT_ROWS:
                    data, value = _scaled(row, factor, node_id)
                if convert and (index, sub) in LEGACY_DROPPED_ROWS:
                    reporter.note('{}: {} not written: {}'.format(
                        where, row.comment or '0x{:04X},{}'.format(index, sub),
                        LEGACY_DROPPED_ROWS[(index, sub)]))
                    continue
                if convert and (index, sub) in LEGACY_X10_ROWS:
                    data, value = _legacy_x10(row, node_id)
                try:
                    if (index, sub) == NODE_ID_OBJECT:   # an NV write: PRE-OP only
                        nvsave.in_pre_op(node, lambda: node.sdo.download(index, sub, data))
                    else:
                        node.sdo.download(index, sub, data)
                    result.written += 1
                    if b2b_s:
                        time.sleep(b2b_s)
                except SdoCommunicationError:
                    if (index, sub) == NODE_ID_OBJECT:
                        continue    # the ID changed under the transfer
                    result.errors.append('{}: no SDO response (0x{:04X},{})'
                                         .format(where, index, sub))
                except SdoAbortedError as exc:
                    if (index, sub) == KT:
                        try:
                            mnm = min(65535, int(round(float(value))))
                            node.sdo.download(*KT_U16, mnm.to_bytes(2, 'little'))
                            result.written += 1
                            reporter.note('{}: this firmware has no 0x3011,14: Kt '
                                          'written to 0x3011,4 as {} mNm/A'.format(where, mnm))
                            continue
                        except (SdoAbortedError, SdoCommunicationError):
                            pass
                    if (index, sub) == LEGACY_POLARITY:
                        polarity = legacy_polarity_data(data)
                        try:
                            node.sdo.download(*POLARITY, polarity)
                            result.written += 1
                            reporter.note('{}: 0x3013,3 is 0x607E on this firmware: '
                                          'wrote 0x{:02X}'.format(where, polarity[0]))
                            continue
                        except (SdoAbortedError, SdoCommunicationError):
                            pass
                    if (index, sub) in OPTIONAL_ROWS and exc.code in NO_OBJECT_ABORTS:
                        reporter.note('{}: this firmware has no 0x{:04X},{} ({}): '
                                      'skipped'.format(where, index, sub, row.comment))
                        continue
                    if (index, sub) == ENC_FILTER and exc.code == 0x06090030:
                        if source_change:
                            result.after_reboot.append((index, sub, data, where, value))
                            reporter.note('{}: encoder filter {} waits for the reboot: this '
                                          'CSV changes the encoder source (0x3033,1 {} -> {}), '
                                          'which takes effect at boot'.format(
                                              where, value, *source_change))
                            continue
                        try:
                            chip = ENC_CHIPS.get(node.sdo.upload(*ENC_CHIP)[0])
                        except (SdoAbortedError, SdoCommunicationError):
                            chip = None
                        if chip:
                            reporter.note('{}: encoder filter {} is not an {} value: '
                                          'refused, the sensor keeps its own setting '
                                          '(0x3013,6)'.format(where, value, chip))
                            continue
                    result.errors.append(
                        '{}: SDO abort 0x{:08X} on 0x{:04X},{} ({})'.format(
                            where, exc.code, index, sub, row.comment))
        reporter.progress(100)
    finally:
        node.sdo.RESPONSE_TIMEOUT = saved[0]
        if saved[1] is not None:
            node.sdo.MAX_RETRIES = saved[1]
    for error in result.errors:
        reporter.warn(error)
    return result


def _encoder_source_change(node, entries, node_id=None):
    """(running, csv) if the CSV's 0x3033,1 row differs from the puck's
    value before the load (the boot's source), else None."""
    want = None
    for r in entries:
        try:
            if not r.command and (int(r.index, 0), int(r.subindex, 0)) == ENC_SOURCE:
                want = encode(r.datatype, r.data, node_id)[1]
        except (TypeError, ValueError, IndexError):
            pass
    if want is None:
        return None
    try:
        have = node.sdo.upload(*ENC_SOURCE)[0]
    except (SdoAbortedError, SdoCommunicationError):
        return None
    return (have, want) if have != want else None


def apply_after_reboot(node, result, reporter=None):
    """Write the rows *result* (an ApplyResult) held for after the reboot:
    the encoder filter of a CSV that changed the encoder source.  The caller
    saves after.  Returns the number written; failures go to result.errors."""
    reporter = reporter or Reporter()
    written = 0
    for index, sub, data, where, value in result.after_reboot:
        try:
            node.sdo.download(index, sub, data)
            written += 1
            result.written += 1
            reporter.note('{}: encoder filter {} written after the reboot'.format(where, value))
        except SdoAbortedError as exc:
            chip = None
            if exc.code == 0x06090030:
                try:
                    chip = ENC_CHIPS.get(node.sdo.upload(*ENC_CHIP)[0])
                except (SdoAbortedError, SdoCommunicationError):
                    pass
            if chip:
                reporter.note('{}: encoder filter {} is not an {} value: refused, the '
                              'sensor keeps its own setting (0x3013,6)'.format(where, value, chip))
            else:
                result.errors.append('{}: SDO abort 0x{:08X} on 0x{:04X},{} after the reboot'
                                     .format(where, exc.code, index, sub))
                reporter.warn(result.errors[-1])
        except SdoCommunicationError:
            result.errors.append('{}: no SDO response (0x{:04X},{}) after the reboot'
                                 .format(where, index, sub))
            reporter.warn(result.errors[-1])
    result.after_reboot = []
    return written


class ConfigError(ValueError):
    """The CSV did not validate."""

    def __init__(self, errors):
        super().__init__('{} invalid line(s):\n  {}'.format(
            len(errors), '\n  '.join(describe(errors))))
        self.errors = errors


def application_row(row):
    """False for a row a wipe keeps: communication and identity
    (0x1000-0x1FFF), the node ID and the CAN termination."""
    if row.kind != 'entry':
        return True
    try:
        index = int(row.index, 0)
    except (TypeError, ValueError):
        return True
    return index >= 0x2000 and index not in (0x21B0, 0x21B2)


def load(node, path, node_id=None, reporter=None, force=False, keep=None):
    """Validate the CSV at *path* against *node*'s dictionary and apply it.

    Raises ConfigError on invalid lines unless *force*.  Returns an
    ApplyResult.  Saving to NVM and rebooting are the caller's (the Session
    has save_all() and reset_node()).  *keep*, a predicate, limits the rows.
    """
    reporter = reporter or Reporter()
    rows = read(path)
    if keep is not None:
        rows = [r for r in rows if keep(r)]
    if node_id is None:
        node_id = node.id
    errors, warnings = validate(rows, node_id, node.object_dictionary)
    for text in describe(warnings):
        reporter.note('Warning, ' + text)
    if errors and not force:
        raise ConfigError(errors)
    for text in describe(errors):
        reporter.warn('Skipping invalid ' + text)
    return apply(node, rows, node_id, reporter)


# ---------------------------------------------------------------------------
# Build a CSV from a puck
# ---------------------------------------------------------------------------
def _format(index, datatype, value):
    """The data column for a value read from the puck, in the templates'
    style: 32-bit words in the manufacturer (0x2xxx) range and INTEGER32 in
    the profile range as hex, everything else decimal; zero as 0."""
    if datatype == 'REAL32':
        return format_real32(value)
    if value == 0:
        return '0'
    if datatype in ('INTEGER32', 'UNSIGNED32') and (
            index.startswith('0x2') or
            (index.startswith('0x6') and datatype == 'INTEGER32')):
        return '-0x{:x}'.format(-value) if value < 0 else '0x{:x}'.format(value)
    return str(value)


def build_from_template(node, template, output, reporter=None, date=None):
    """Write *output*: *template* with the puck's current values.

    Communication objects (0x1xxx) keep the template's text — they carry the
    ``$ID`` expressions that make a CSV portable between node IDs.  Every
    other object is read from *node* and decoded by its datatype (signed and
    float values come back as such; configtest read everything unsigned, so
    a negative INTEGER32 came out as 0xffffffff, which the loader rejects).
    The Version row is stamped with *date*.  Returns the number of values
    read.
    """
    reporter = reporter or Reporter()
    date = date or datetime.date.today().isoformat()
    with open(template, newline='') as f:
        lines = f.read().splitlines()
    rows = parse(lines)
    out_lines = []
    count = 0
    entries = sum(1 for r in rows if r.kind == 'entry')
    for row in rows:
        if row.kind == 'comment' and row.text.startswith(
                '# Board serial (0x1018,4):'):
            continue                    # a template made from an old export
        if row.kind == 'comment' and 'This is a CANopen' in row.text:
            out_lines.append('# This is a CANopen config template for - '
                             + output)
            continue
        if row.kind != 'entry' or len(row.fields) != 6:
            out_lines.append(row.text)
            continue
        try:
            if (int(row.index, 0), int(row.subindex, 0)) in BOARD_CALIBRATION:
                continue                # a template made from an old export
        except (TypeError, ValueError):
            pass
        fields = list(row.fields)
        if row.comment.startswith('Version') and row.command == 'FILE_VERSION':
            fields[5] = 'V1.0.0 ({})'.format(date)
        elif row.index and row.subindex and \
                not row.index.lower().startswith('0x1'):
            reporter.check_abort()
            index, sub = int(row.index, 0), int(row.subindex, 0)
            try:
                raw = node.sdo.upload(index, sub)
                value = decode(row.datatype, raw)
            except SdoAbortedError as exc:
                if (index, sub) in OPTIONAL_ROWS and exc.code in NO_OBJECT_ABORTS:
                    value = None
                elif (index, sub) != KT:
                    raise
                else:
                    value = float(int.from_bytes(node.sdo.upload(*KT_U16)[:2],
                                                 'little'))
            if value is None:
                reporter.note('0x{:04X},{} is not in this firmware: the '
                              'template\'s {} kept'.format(index, sub, fields[5]))
            else:
                fields[5] = _format(row.index, row.datatype, value)
                count += 1
            reporter.progress(100 * count // max(entries, 1))
        buf = []
        csv.writer(_Collect(buf), lineterminator='').writerow(fields)
        out_lines.append(buf[0])
    with open(output, 'w', newline='') as f:
        f.write('\n'.join(out_lines) + '\n')
    reporter.progress(100)
    return count


def template_for(node):
    """The shipped blank template for *node*'s model (0x1018,2), e.g.
    P4-42-Blank.csv.  A board variant with its own template,
    <model>-<product code>-Blank.csv (P4-37-1323-Blank.csv: 20 mOhm shunts,
    gains 7.49/4.32, where P4-37-Blank.csv is the 1950's), is preferred.
    Raises ValueError when the model is unknown or has no template."""
    from . import can_backend, paths
    raw = node.sdo.upload(0x1018, 2)
    code = int.from_bytes(raw[:4], 'little')
    model = can_backend.model_from_product_code(code)
    shipped = paths.templates()
    for name in (('{}-{}-Blank.csv'.format(model, code),
                  '{}-Blank.csv'.format(model)) if model else ()):
        if name in shipped:
            return paths.template(name)
    raise ValueError('no config template for product code 0x{:08x} '
                     '(model {}); shipped: {}'.format(code, model,
                                                      ', '.join(shipped)))


def export_node(node, output, template=None, reporter=None, date=None):
    """Write *output*: *template* (default: template_for(node)) filled with
    the puck's current values.  Returns (template path, values read)."""
    template = template or template_for(node)
    return template, build_from_template(node, template, output, reporter,
                                         date)


def write_table(path, header, rows, columns=('Parameter', 'Value')):
    """A two-column export: a ``# header`` line, the column names, then
    (name, value) rows; None is written as an empty cell."""
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow([header if header.startswith('#')
                         else '# ' + header])
        writer.writerow(list(columns))
        for name, value in rows:
            writer.writerow([name, '' if value is None else value])


def read_table(path, names=None, convert=float):
    """{name: convert(value)} from a write_table file, in file order.  With
    *names*, other rows are ignored; empty values are skipped."""
    out = {}
    with open(path, newline='') as f:
        for row in csv.reader(f):
            if len(row) < 2 or not row[0] or row[0].startswith('#'):
                continue
            if names is not None and row[0] not in names:
                continue
            if not row[1].strip():
                continue
            try:
                out[row[0]] = convert(row[1])
            except ValueError:
                continue
    return out


def set_entry(path, index, sub, datatype, value, comment=''):
    """Set the data of the (*index*, *sub*) row in the CSV at *path*, in place.

    Every matching row is updated; if there is none, one is appended.  The
    file is otherwise left exactly as it was.  Returns True if a row was
    updated, False if one was appended.
    """
    with open(path, newline='') as f:
        lines = f.read().splitlines()
    found = False
    for n, row in enumerate(parse(lines)):
        if row.kind != 'entry' or len(row.fields) != 6 or row.command:
            continue
        if _int(row.index) == index and _int(row.subindex) == sub:
            fields = list(row.fields)
            fields[5] = str(value)
            buf = []
            csv.writer(_Collect(buf), lineterminator='').writerow(fields)
            lines[n] = buf[0]
            found = True
    if not found:
        buf = []
        csv.writer(_Collect(buf), lineterminator='').writerow(
            [comment, '', '0x{:04X}'.format(index), str(sub), datatype, str(value)])
        lines.append(buf[0])
    with open(path, 'w', newline='') as f:
        f.write('\n'.join(lines) + '\n')
    return found


class _Collect:
    def __init__(self, buf):
        self.buf = buf

    def write(self, text):
        self.buf.append(text)


# ---------------------------------------------------------------------------
# PDO COB-IDs after a node-ID change
# ---------------------------------------------------------------------------
#: The predefined connection set — the same mapping the config CSV templates
#: as ``<base> | $ID`` (RPDO1-4 @ 0x1400-0x1403:1, TPDO1-4 @ 0x1800-0x1803:1).
PDO_COB_BASES = {
    0x1400: 0x200, 0x1401: 0x300, 0x1402: 0x400, 0x1403: 0x500,   # RPDO1-4
    0x1800: 0x180, 0x1801: 0x280, 0x1802: 0x380, 0x1803: 0x480,   # TPDO1-4
}
_PDO_VALID_BIT = 0x80000000    # bit31: 1 = PDO invalid/disabled


def pdo_cob_id_changes(node, new_id, from_ids, predefined=False):
    """The PDO COB-ID writes that would put the PDOs whose node field is in
    *from_ids* on *new_id*: [(index, current, target)], one per PDO that
    would change.  The function code becomes the predefined one and the high
    bits (bit 31 valid, bit 30 RTR) stay, so a disabled PDO stays disabled.
    With *predefined*, a PDO on its own predefined function code moves
    whatever node it names: base | 5 on node 2 is what a stale node ID
    leaves, not a configuration.  Any other PDO keyed to another node (a
    cross-link, e.g. a TPDO on another node's RPDO) is someone's
    configuration: left alone.  Raises if a COB-ID cannot be read."""
    from_ids = {i & 0x7F for i in from_ids}
    changes = []
    for index, base in sorted(PDO_COB_BASES.items()):
        cur = int.from_bytes(node.sdo.upload(index, 1)[:4], 'little')
        own_base = (cur & 0x780) == base
        if (cur & 0x7F) not in from_ids and not (predefined and own_base):
            continue
        target = (cur & ~0x7FF) | base | (new_id & 0x7F)
        if target != cur:
            changes.append((index, cur, target))
    return changes


def describe_cob_id_change(index, cur, target):
    kind = 'RPDO' if index < 0x1800 else 'TPDO'
    off = ' (disabled)' if target & _PDO_VALID_BIT else ''
    return '{}{} {:#06x},1: 0x{:03X} -> 0x{:03X}{}'.format(
        kind, (index & 0xF) + 1, index, cur & 0x7FF, target & 0x7FF, off)


def write_cob_id(node, index, cur, target):
    """Write a PDO COB-ID.  CiA 301 (and 5.x, which aborts 0x06090030) refuse
    a new identifier on a valid PDO, so a valid -> valid change goes through
    invalid first: 0x80000000 | target, then target.  4.3.x takes either."""
    if not (cur | target) & _PDO_VALID_BIT and (cur ^ target) & 0x7FF:
        node.sdo.download(index, 1, (target | _PDO_VALID_BIT).to_bytes(4, 'little'))
    node.sdo.download(index, 1, target.to_bytes(4, 'little'))


def remap_pdo_cob_ids(node, new_id, old_id=None, save=True, verify=True,
                      log=print, from_ids=None, predefined=False):
    """Move a node's PDO COB-IDs to `new_id` -- the standalone equivalent of
    the config CSV's `<base> | $ID` templating, for use after a Set-ID change
    (this does NOT change the node ID itself).

    * A bare Set-ID (NetCfg + reset) on 4.3.x leaves all 8 COB-IDs at
      `base | old_id`; 5.x moves those that equal the old node's predefined
      ones at boot (parseReloadCanId), which leaves this nothing to do.
    * A plain write is RAM-only, so an explicit Save of communication
      (nvsave.save_comm) commits it -- hence save=True.

    Only PDOs whose node field is in *from_ids* (default: {old_id}, or every
    PDO when neither is given) move, and with *predefined* also every PDO on
    its own predefined function code; see pdo_cob_id_changes().  Logs each
    change.  Returns (ok, results), results a list of (index, target, readback).
    """
    if from_ids is None:
        from_ids = range(128) if old_id is None else {old_id}
    try:
        changes = pdo_cob_id_changes(node, new_id, from_ids, predefined)
    except Exception as e:
        log("  remap: COB-ID read failed ({})".format(e))
        return False, []
    results = []
    ok = True
    for index, cur, target in changes:
        rb = None
        try:
            write_cob_id(node, index, cur, target)
            if verify:
                rb = int.from_bytes(node.sdo.upload(index, 1)[:4], 'little')
                if rb != target:
                    log("  remap {:#06x}: VERIFY MISMATCH wrote 0x{:08X} read 0x{:08X}"
                        .format(index, target, rb))
                    ok = False
        except Exception as e:
            log("  remap {:#06x}: write failed ({})".format(index, e))
            ok = False
        else:
            log("  " + describe_cob_id_change(index, cur, target))
        results.append((index, target, rb))

    if save and changes:
        try:
            nvsave.save_comm(node)   # commit RAM -> NV
        except Exception as e:
            log("  remap save FAILED ({}) -- COB-IDs are in RAM only and will "
                "revert on reboot".format(e))
            ok = False
    return ok, results
