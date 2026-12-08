"""p4core.actuator.outenc: the output-side encoder, and the external MA900B
in the encoder filter and the chip maps."""

import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__),
                                                '..', '..')))

from p4core import config_csv                                          # noqa: E402
from p4core.actuator import encfilter, outenc, plans, prereqs, steps   # noqa: E402

_FMT = {outenc.OD_SOURCE: 'B', outenc.OD_CHIP: 'B', outenc.OD_STATUS: 'B',
        outenc.OD_FAULT: 'B', outenc.OD_DIR: 'B', outenc.OD_CORNER: 'H',
        outenc.OD_WINDOW_MS: 'H', outenc.OD_DEVIATION: 'i',
        outenc.OD_POSITION: 'i', (0x3013, 6): 'B', (0x3013, 12): 'B'}


class _Sdo:
    def __init__(self, od):
        self.od = od

    def upload(self, index, sub):
        if (index, sub) not in self.od:
            raise KeyError((index, sub))
        return struct.pack('<' + _FMT.get((index, sub), 'I'), self.od[(index, sub)])

    def download(self, index, sub, data):
        fmt = _FMT.get((index, sub), 'I')
        self.od[(index, sub)] = struct.unpack('<' + fmt, data)[0]


class Node:
    def __init__(self, od):
        self.sdo = _Sdo(dict(od))


def _output_od(kw=None):
    od = {outenc.OD_SOURCE: 2, outenc.OD_CHIP: 5, outenc.OD_STATUS: 0,
          outenc.OD_FAULT: 0, outenc.OD_RAW: 1000, outenc.OD_ZERO: 0,
          outenc.OD_DIR: 0, outenc.OD_CORNER: 100, outenc.OD_WINDOW: 0,
          outenc.OD_WINDOW_MS: 0, outenc.OD_ARC_LO: 0, outenc.OD_ARC_HI: 0,
          outenc.OD_DEVIATION: 0, outenc.OD_POSITION: 0,
          (0x6091, 1): 100, (0x6091, 2): 1}
    od.update(kw or {})
    return od


class TestStatus(unittest.TestCase):
    def test_no_output_encoder(self):
        self.assertIsNone(outenc.read_status(Node({})))                  # STM32
        self.assertIsNone(outenc.read_status(Node({outenc.OD_SOURCE: 0})))
        self.assertEqual('no output encoder', outenc.describe(None))

    def test_reads_the_settings(self):
        st = outenc.read_status(Node(_output_od()))
        self.assertEqual((100, 1), st['gear'])
        self.assertEqual(1.0, st['corner_hz'])
        self.assertIn('RAIK060', outenc.describe(st))
        outenc.check_sensor(st)

    def test_chip_names(self):
        self.assertIsNone(outenc.chip_name(0))
        self.assertEqual('RAIK045', outenc.chip_name(4))
        self.assertEqual('RAIK060 (multi-turn)', outenc.chip_name(0x85))

    def test_check_refuses(self):
        cases = [(dict(), None),
                 ({outenc.OD_CHIP: 0}, 'no output sensor'),
                 ({(0x6091, 2): 0}, '0x6091'),
                 ({outenc.OD_STATUS: 2}, 'self-calibrated'),
                 ({outenc.OD_CHIP: 4, outenc.OD_STATUS: 2}, 'sensor fault'),
                 ({outenc.OD_STATUS: 1}, 'CRC'),
                 ({outenc.OD_FAULT: 4}, 'deviation')]
        for kw, text in cases:
            st = outenc.read_status(Node(_output_od(kw)))
            if text is None:
                outenc.check_sensor(st)
                continue
            with self.assertRaises(outenc.OutEncError) as cm:
                outenc.check_sensor(st)
            self.assertIn(text, str(cm.exception))


class TestRatio(unittest.TestCase):
    def test_quotient(self):
        # The output moved 1000 counts and the deviation +10: the motor 990.
        self.assertAlmostEqual(1000 / 990.0, outenc.quotient(1000, 10))
        with self.assertRaises(outenc.OutEncError):
            outenc.quotient(10, 10)

    def test_judge(self):
        self.assertEqual('ok', outenc.judge_ratio(1.01))
        self.assertEqual('reversed', outenc.judge_ratio(-0.99))
        self.assertEqual('ratio', outenc.judge_ratio(1.1))
        self.assertEqual('ratio', outenc.judge_ratio(0.0))

    def test_counts_per_degree(self):
        self.assertAlmostEqual(4096 * 100 / 360.0,
                               outenc.motor_counts_per_output_deg((100, 1)))

    def test_window(self):
        self.assertEqual(outenc.WINDOW_FLOOR_CTS, outenc.suggest_window(3))
        self.assertEqual(300, outenc.suggest_window(-100))


class TestZero(unittest.TestCase):
    T = outenc.TURN
    M = int(round(outenc.ARC_MARGIN_DEG / 360.0 * outenc.TURN))

    def test_travel_away_from_raw_zero(self):
        lo, hi = self.T // 4, self.T // 2
        pts = range(lo, hi, 100)
        last = pts[-1]
        zero, a, b = outenc.zero_for_travel(pts)
        # The gap runs from the travel's end round to its start.
        self.assertEqual((last + (self.T - last + lo) // 2) % self.T, zero)
        self.assertEqual((lo - zero) % self.T - self.M, a)
        self.assertEqual((last - zero) % self.T + self.M, b)
        self.assertLess(a, b)

    def test_travel_across_raw_zero(self):
        # The joint's travel crosses the sensor's own zero: the gap does not.
        pts = list(range(self.T - 5000, self.T, 50)) + list(range(0, 5000, 50))
        zero, a, b = outenc.zero_for_travel(pts)
        self.assertTrue(5000 < zero < self.T - 5000)
        for p in pts:
            self.assertTrue(a <= (p - zero) % self.T <= b)

    def test_no_motion_or_full_turn(self):
        with self.assertRaises(outenc.OutEncError):
            outenc.zero_for_travel([7, 7, 7])
        with self.assertRaises(outenc.OutEncError):
            outenc.zero_for_travel(range(0, self.T, 1000))

    def test_writes(self):
        n = Node(_output_od())
        outenc.write_zero(n, 123, 4, 5)
        outenc.write_direction(n, True)
        st = outenc.read_status(n)
        self.assertEqual((123, (4, 5), True), (st['zero'], st['arc'], st['reversed']))


class TestMA900B(unittest.TestCase):
    def test_maps(self):
        self.assertEqual('MA900B', config_csv.ENC_CHIPS[3])
        self.assertEqual('MA900B', encfilter.CHIPS[3])
        self.assertIn((0x3033, 11), config_csv.BOARD_CALIBRATION)
        for row in ((0x3033, 1), (0x3033, 12), (0x3033, 15), (0x3036, 5)):
            self.assertIn(row, config_csv.OPTIONAL_ROWS)
        self.assertNotIn((0x606A, 0), config_csv.OPTIONAL_ROWS)

    def test_filter_chosen(self):
        # A P4-37 (K64, MA702 on board) running an external MA900B that
        # holds its default FW 8.
        n = Node({(0x1018, 2): 1323, (0x3013, 6): 0, (0x3013, 12): 3,
                  (0x3013, 9): 0x80})
        p = encfilter.plan(n)
        self.assertEqual('MA900B', p['encoder'])
        self.assertEqual(0x90, p['target'])      # FW 9, 512 us
        self.assertTrue(p['change'])
        self.assertEqual(0x80, p['running'])
        self.assertLess(p['lag_deg'], encfilter.LAG_BUDGET_DEG)
        self.assertEqual('MA900B', encfilter.encoder_of(n))
        # Even when the product code is not known.
        n = Node({(0x1018, 2): 1, (0x3013, 6): 0x90, (0x3013, 12): 3,
                  (0x3013, 9): 0x90})
        p = encfilter.plan(n)
        self.assertEqual((0x90, False), (p['target'], p['change']))

    def test_settings_and_model(self):
        table = encfilter.ENCODERS['MA900B']
        self.assertEqual(set(fw << 4 for fw in range(1, 16)), set(table))
        self.assertNotIn(0, table)               # 0 = leave the sensor's own
        fn, zeta = encfilter.tracking_model('MA900B', 0x90, {})
        self.assertEqual(int(round(1e6 / (2 * 3.141592653589793 * 512))), fn)
        self.assertEqual(1000, zeta)
        self.assertEqual((0, 0), encfilter.tracking_model('MA900B', 0, {}))

    def test_external_magalpha_left_alone(self):
        # An external MA736 (0x3033,1 = 1): identified, never written.
        n = Node({(0x1018, 2): 1323, (0x3013, 6): 0x40, (0x3013, 12): 1,
                  (0x3013, 9): 0, (0x3033, 1): 1})
        p = encfilter.plan(n)
        self.assertEqual('MA736', p['encoder'])
        self.assertEqual((0x40, False, None), (p['target'], p['change'],
                                               p['lag_deg']))

    def test_onboard_unchanged(self):
        n = Node({(0x1018, 2): 1323, (0x3013, 6): 0x40, (0x3013, 9): 0})
        self.assertEqual('MA702', encfilter.plan(n)['encoder'])


class TestStep(unittest.TestCase):
    def test_registered(self):
        self.assertIn('output', steps.STEP_KEYS)
        self.assertLess(steps.STEP_KEYS.index('runout'),
                        steps.STEP_KEYS.index('output'))
        self.assertIn('output', plans.EXTENDED)
        self.assertIn('output', prereqs.DEPS)
        self.assertEqual(('output_encoder',), steps.NEEDS['output'])

    def test_present(self):
        class Dev:
            node = Node(_output_od())
        st = next(s for s in steps.STEPS if s.key == 'output')
        self.assertIn('RAIK060', st.present(Dev()))
        Dev.node = Node({})
        self.assertEqual('no output encoder', st.present(Dev()))


if __name__ == '__main__':
    unittest.main()
