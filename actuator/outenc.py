"""outenc.py -- the output-side absolute encoder (K64, 0x3033,1 = 2).

stm32 notes/encoder-options-plan.md 3.6 and docs/ExternalEncoder.md.  A
RAIK045 or RAIK060 on the output shaft corrects the position the loop closes
on; the on-board sensor keeps commutation and velocity.  The firmware reads
every setting at boot, so what this module writes takes effect after a Save
and a reboot.

Commissioning (the 'output' step, steps.py):

  1. The sensor answers (0x3033,20) and reads without fault (0x3033,7/19).
     A RAIK060 that reads "sensor fault" has not been self-calibrated (nE
     low): that needs 100-500 rpm of continuous output rotation, before the
     travel stops go on, with Vishay's push-button or tool.
  2. Ratio and direction: PP moves of the motor, comparing the output
     position (0x60E4,1, already in 0x6064 counts through 0x6091 and the
     direction 0x3033,12) with the motor's own travel.  The quotient is +1
     when both are right; -1 is a reversed direction, which the step
     corrects.  Any other value is a wrong 0x6091: a fault, not a fix.
  3. Backlash: the deviation (0x3033,18) at one place approached from each
     side.  The deviation window (0x3033,14) must sit above it plus the
     compliance at full load; the step suggests one and writes nothing.
  4. Zero and travel arc, by hand with the drive off: the joint is moved
     through its whole travel while the raw output count (0x3033,10) is
     sampled.  The zero goes in the middle of the largest unused gap, the
     arc is the travel seen plus ARC_MARGIN_DEG each side.
"""

import struct

OD_SOURCE = (0x3033, 1)
OD_PROTOCOL = (0x3033, 2)
OD_STATUS = (0x3033, 7)
OD_RAW = (0x3033, 10)
OD_ZERO = (0x3033, 11)
OD_DIR = (0x3033, 12)
OD_CORNER = (0x3033, 13)      # 0.01 Hz
OD_WINDOW = (0x3033, 14)      # 0x6064 counts
OD_WINDOW_MS = (0x3033, 15)
OD_ARC_LO = (0x3033, 16)
OD_ARC_HI = (0x3033, 17)
OD_DEVIATION = (0x3033, 18)
OD_FAULT = (0x3033, 19)
OD_CHIP = (0x3033, 20)
OD_POSITION = (0x60E4, 1)
OD_GEAR = ((0x6091, 1), (0x6091, 2))   # motor revs, shaft revs
#: The on-board A/B velocity (step 6): the source and the cross-check window.
OD_VEL_SOURCE = (0x606A, 0)
OD_AB_WINDOW = (0x3036, 5)
OD_AB_DEV = (0x3036, 6)

SOURCE_ONBOARD, SOURCE_EXTERNAL, SOURCE_OUTPUT = 0, 1, 2
VEL_SOURCE_AB = 0x8000

#: 0x3033,20: the sensor the boot probe found; +0x80 for the multi-turn frame.
OUTPUT_CHIPS = {4: 'RAIK045', 5: 'RAIK060'}
MULTITURN = 0x80
#: 0x3033,7, the last read.
STATUS = {0: 'ok', 1: 'CRC error', 2: 'sensor fault', 3: 'no frame',
          4: 'bad configuration'}
STATUS_SENSOR = 2
#: 0x3033,19.
FAULTS = {0: 'none', 1: 'bad reads', 2: 'outside the arc',
          3: 'crossed the zero', 4: 'deviation', 5: 'settings (0x6091)',
          6: 'no sensor'}

TURN = 1 << 18                # raw counts per output turn
MOTOR_CTS = 4096              # 0x6064 counts per motor turn

#: The ratio check's PP move, output degrees; the joint goes this far past
#: where it stands (plus PRELOAD_FRACTION of it) and back.
MOVE_DEG = 5.0
PRELOAD_FRACTION = 0.25
#: |quotient - 1| above this is a wrong 0x6091 (or slip).
RATIO_TOLERANCE = 0.02
#: The arc's margin beyond the travel recorded by hand, output degrees.
ARC_MARGIN_DEG = 1.0
#: The suggested deviation window: this many times the backlash, never below
#: WINDOW_FLOOR_CTS (0x6064 counts); compliance at load comes on top.
WINDOW_BACKLASH_X = 3.0
WINDOW_FLOOR_CTS = 50


class OutEncError(RuntimeError):
    pass


def _up(node, od, fmt):
    raw = bytes(node.sdo.upload(*od))
    size = struct.calcsize('<' + fmt)
    return struct.unpack('<' + fmt, raw[:size].ljust(size, b'\0'))[0]


def _down(node, od, fmt, value):
    node.sdo.download(od[0], od[1], struct.pack('<' + fmt, int(value)))


def chip_name(code):
    """'RAIK060 (multi-turn)' for 0x85; None for 0 (none found)."""
    if not code:
        return None
    name = OUTPUT_CHIPS.get(code & 0x7F, 'chip {}'.format(code & 0x7F))
    return name + (' (multi-turn)' if code & MULTITURN else '')


def source(node):
    """0x3033,1, or None where the firmware has no external encoder (STM32,
    and older K64 firmware)."""
    try:
        return _up(node, OD_SOURCE, 'B')
    except Exception:
        return None


def read_status(node):
    """What the drive's output encoder is set to and reads now, or None when
    it has none (0x3033,1 != 2)."""
    if source(node) != SOURCE_OUTPUT:
        return None
    gear = tuple(_up(node, od, 'I') for od in OD_GEAR)
    return dict(
        chip=_up(node, OD_CHIP, 'B'), status=_up(node, OD_STATUS, 'B'),
        fault=_up(node, OD_FAULT, 'B'), raw=_up(node, OD_RAW, 'I'),
        zero=_up(node, OD_ZERO, 'I'), reversed=bool(_up(node, OD_DIR, 'B')),
        corner_hz=_up(node, OD_CORNER, 'H') / 100.0,
        window=_up(node, OD_WINDOW, 'I'), window_ms=_up(node, OD_WINDOW_MS, 'H'),
        arc=(_up(node, OD_ARC_LO, 'I'), _up(node, OD_ARC_HI, 'I')),
        deviation=_up(node, OD_DEVIATION, 'i'),
        position=_up(node, OD_POSITION, 'i'), gear=gear)


def describe(st):
    """One line for a step table."""
    if st is None:
        return 'no output encoder'
    return '{}, zero {}, {}, corner {:.2f} Hz, fault {}'.format(
        chip_name(st['chip']) or 'not found', st['zero'],
        'reversed' if st['reversed'] else 'direct', st['corner_hz'],
        FAULTS.get(st['fault'], st['fault']))


def check_sensor(st):
    """Raise OutEncError when the sensor cannot be commissioned as it is."""
    if not st['chip']:
        raise OutEncError('no output sensor answered at boot (0x3033,20 = 0): '
                          'check 0x3033,2-5 and the wiring')
    if st['gear'][0] == 0 or st['gear'][1] == 0:
        raise OutEncError('0x6091 (gear ratio) is not set')
    if st['status'] == STATUS_SENSOR and st['chip'] & 0x7F == 5:
        raise OutEncError('the RAIK060 reports a sensor fault (nE low): it '
                          'has not been self-calibrated since it was mounted '
                          '(100-500 rpm of output rotation, push-button or '
                          'Vishay tool), or its airgap is out of range')
    if st['status']:
        raise OutEncError('the output sensor reads {} (0x3033,7 = {})'.format(
            STATUS.get(st['status'], '?'), st['status']))
    if st['fault']:
        raise OutEncError('output encoder fault: {} (0x3033,19 = {}); reset '
                          'the fault first'.format(
                              FAULTS.get(st['fault'], '?'), st['fault']))


def motor_counts_per_output_deg(gear):
    motor, shaft = gear
    return MOTOR_CTS * motor / float(shaft) / 360.0


def quotient(d_position, d_deviation):
    """Output travel over motor travel, both in 0x6064 counts: the output
    moved d_position (0x60E4,1) and the deviation (output less motor)
    d_deviation, so the motor moved d_position - d_deviation."""
    motor = d_position - d_deviation
    if motor == 0:
        raise OutEncError('the motor did not move')
    return d_position / float(motor)


def judge_ratio(q, tolerance=RATIO_TOLERANCE):
    """'ok', 'reversed' or 'ratio' (0x6091 wrong, or the output slipped)."""
    if abs(q - 1.0) <= tolerance:
        return 'ok'
    if abs(q + 1.0) <= tolerance:
        return 'reversed'
    return 'ratio'


def suggest_window(backlash_cts):
    return int(max(WINDOW_FLOOR_CTS, round(WINDOW_BACKLASH_X * abs(backlash_cts))))


def zero_for_travel(samples, margin_deg=ARC_MARGIN_DEG):
    """(zero, arc_lo, arc_hi) for raw output counts *samples* taken across
    the travel: the zero in the middle of the largest gap between them on
    the circle, the arc the travel relative to that zero widened by
    *margin_deg* each side (kept inside the gap)."""
    pts = sorted(set(int(s) % TURN for s in samples))
    if len(pts) < 2:
        raise OutEncError('the joint did not move')
    gaps = [((pts[(i + 1) % len(pts)] - p) % TURN or TURN, p)
            for i, p in enumerate(pts)]
    gap, start = max(gaps)
    margin = int(round(margin_deg / 360.0 * TURN))
    if gap < 2 * margin + 2:
        raise OutEncError('the travel covers the whole turn: no unused arc '
                          'for the zero')
    zero = (start + gap // 2) % TURN
    lo = (min((p - zero) % TURN for p in pts)) - margin
    hi = (max((p - zero) % TURN for p in pts)) + margin
    return zero, max(lo, 1), min(hi, TURN - 1)


def write_zero(node, zero, arc_lo, arc_hi):
    for od, v in ((OD_ZERO, zero), (OD_ARC_LO, arc_lo), (OD_ARC_HI, arc_hi)):
        _down(node, od, 'I', v)


def write_direction(node, reversed_):
    _down(node, OD_DIR, 'B', 1 if reversed_ else 0)


def read_settled(node, samples=10):
    """(position, deviation) averaged over *samples* reads: the output
    position 0x60E4,1 and 0x3033,18, read in pairs."""
    pos = dev = 0
    for _ in range(samples):
        pos += _up(node, OD_POSITION, 'i')
        dev += _up(node, OD_DEVIATION, 'i')
    return pos / float(samples), dev / float(samples)


def ab_status(node):
    """The on-board A/B velocity's settings (K64, step 6), or None."""
    try:
        return dict(selected=_up(node, OD_VEL_SOURCE, 'H') == VEL_SOURCE_AB,
                    window=_up(node, OD_AB_WINDOW, 'H'),
                    deviation=_up(node, OD_AB_DEV, 'i'))
    except Exception:
        return None
