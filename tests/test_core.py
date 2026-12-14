import contextlib
import io
import math
import os
import tempfile
import threading
import unittest
from unittest import mock

from canopen.sdo.exceptions import SdoAbortedError, SdoCommunicationError

import fake  # noqa: F401
from fake import FakeNode, cia_cob_ids, pre_op_only

from p4core import app_settings, calibrate, cli, ezero, flash, ops, paths
from p4core.reporter import Aborted, ConsoleReporter, RecordingReporter, Reporter


class TestFlashEnums(unittest.TestCase):
    def test_flashloader_protocol_values(self):
        """The flashloader's ProgramCommand numbering; a wrong one erases or
        launches at the wrong moment."""
        F = flash.FlashCommand
        self.assertEqual((F.NO_OPERATION, F.START, F.END, F.ERASE, F.LAUNCH, F.RESET),
                         (0, 1, 2, 3, 4, 5))

    def test_result_values(self):
        R = flash.FlashResult
        self.assertEqual([R.SUCCESS, R.FILE_NOT_FOUND, R.CANDEV_FAILED, R.RESET_FAILED,
                          R.VERSION_INCOMPATIBLE, R.EXTENSION_INVALID, R.ERASE_FAILED,
                          R.FLASH_FAILED, R.CRC_MISMATCH, R.AUTH_FAILED], list(range(10)))
        for r in R:
            self.assertNotEqual(flash.describe(r), 'unknown result')

    def test_version(self):
        self.assertEqual(flash.get_version((4 << 24) | (12 << 8) | 3), '4.12.3')
        node = FakeNode()
        node.values[(0x100A, 0)] = b'5.1.0\x00'
        self.assertEqual(flash.read_version(node), '5.1.0')
        node.values[(0x100A, 0)] = ((2 << 24) | (1 << 8)).to_bytes(4, 'little')
        self.assertEqual(flash.read_version(node), '2.1.0')

    def test_missing_and_bad_files(self):
        self.assertEqual(flash.flash(None, 5, '/nonexistent.bin'),
                         flash.FlashResult.FILE_NOT_FOUND)
        with tempfile.NamedTemporaryFile(suffix='.hex') as f:
            self.assertEqual(flash.flash(None, 5, f.name),
                             flash.FlashResult.EXTENSION_INVALID)


class TestReporter(unittest.TestCase):
    def test_abort_interrupts_sleep(self):
        r = Reporter()
        threading.Timer(0.05, r.abort).start()
        with self.assertRaises(Aborted):
            r.sleep(5)

    def test_console_confirm_not_interactive(self):
        out = io.StringIO()
        r = ConsoleReporter(stream=out, interactive=False)
        self.assertFalse(r.confirm('go?'))
        self.assertTrue(r.confirm('go?', default=True))
        self.assertTrue(ConsoleReporter(stream=out, assume_yes=True).confirm('go?'))

    def test_console_progress_to_a_pipe(self):
        out = io.StringIO()
        r = ConsoleReporter(stream=out, interactive=False)
        for p in range(101):
            r.progress(p)
        self.assertEqual(out.getvalue().count('%'), 11)


class TestPaths(unittest.TestCase):
    def test_data(self):
        self.assertTrue(os.path.isfile(paths.puck4_eds()))
        self.assertTrue(os.path.isfile(paths.flashloader_eds()))
        self.assertIn('P4-42-Blank.csv', paths.templates())

    def test_settings(self):
        with tempfile.TemporaryDirectory() as d:
            s = app_settings.AppSettings('x', directory=d)
            s['port'] = 'can1'
            self.assertEqual(app_settings.AppSettings('x', directory=d).get('port'), 'can1')
            with open(os.path.join(d, 'settings.json'), 'w') as f:
                f.write('{corrupt')
            self.assertEqual(app_settings.AppSettings('x', directory=d).as_dict(), {})


class SimPuck(FakeNode):
    """Enough of a puck for the calibrations: the d-axis current follows ud,
    the rotor follows the field angle, the current sense sees both."""

    RES = 4096
    POLES = 14
    E_ZERO = 1234 % (4096 // 7)
    POLARITY = -1
    GAIN_RATIO = 1.02          # beta reads 2 % low

    def __init__(self, bias=(2048 * 16, 2050 * 16), stuck=False):
        super().__init__(5)
        self.stuck = stuck
        self.bias = bias
        for name, sub, value in [
                ('MfgSoftwareVersion', None, b'5.0.0'),
                ('EncoderConfig', 'Resolution', self.RES),
                ('Calibration', 'poles', self.POLES),
                ('Calibration', 'i_peak', 10000),
                ('Calibration', 'i_cal', 1000),
                ('Calibration', 'e_zero', 0),
                ('Calibration', 'e_polarity', 1),
                ('Alpha', 'Gainfactor', 4096), ('Beta', 'Gainfactor', 4096),
                ('Alpha', 'Bias', 0), ('Beta', 'Bias', 0),
                ('Motor', 'ud', 0), ('Motor', 'uq', 0), ('Theta_e', None, 0),
                ('SetModeOfOperation', None, 0), ('ControlWord', None, 0),
                ('Save', 'Single', 0), ('PositionFeedback', None, 100)]:
            self.set(name, sub, value)
        self.hook_read('Motor', 'id', self._id)
        self.hook_read('Encoder', 'RawPosition', self._raw)
        self.hook_read('Alpha', 'Filtered', lambda: self._sense(math.cos, 0))
        self.hook_read('Beta', 'Filtered', lambda: self._sense(math.sin, 1))
        self.turns = 0.0
        self.last_theta = 0
        # As stm32 september-release: a save while the bridge switches (any
        # mode but IDLE) is refused with 0x08000022.
        for sub in ('All', 'Single'):
            self.hook_write('Save', sub, self._refuse_while_driving)

    def _refuse_while_driving(self, value):
        if self.get('SetModeOfOperation'):
            raise SdoAbortedError(0x08000022)

    def _ud(self):
        return self.get('Motor', 'ud') if self.get('SetModeOfOperation') == 12 else 0

    def _id(self):
        # per-mille of i_peak: 1 A at ud 1000
        return min(self._ud() / 10, 1000)

    def _theta(self):
        return self.get('Theta_e') % 65536

    def _raw(self):
        if self.stuck:
            return 77
        theta = self._theta()
        step = (theta - self.last_theta + 32768) % 65536 - 32768
        self.last_theta = theta
        self.turns += step / 65536.0
        cpe = self.RES / (self.POLES // 2)
        return int(round(self.E_ZERO + self.POLARITY * self.turns * cpe)) % self.RES

    def _sense(self, fn, ch):
        amp = self._id() / 1000.0 * 10000 / 1000 * 800   # 800 Q12.4 counts per A
        if ch:
            amp /= self.GAIN_RATIO
        return int(self.bias[ch] + amp * fn(2 * math.pi * self._theta() / 65536))


def quick(r):
    r.sleep = lambda s: None
    return r


class TestCalibrate(unittest.TestCase):
    def test_bias(self):
        puck = SimPuck()
        res = calibrate.calibrate_bias(puck, quick(RecordingReporter()))
        self.assertTrue(res['ok'])
        self.assertEqual(puck.get('Alpha', 'Bias'), 2048 * 16)
        self.assertIn(((0x1010 + 0, 4), (0x3009 << 8) | 3),
                      [(k, v) for k, v in puck.writes if k == puck.key('Save', 'Single')])
        self.assertEqual(puck.get('SetModeOfOperation'), 0)

    def test_bias_out_of_bounds_declined(self):
        puck = SimPuck(bias=(2300 * 16, 2048 * 16))
        with self.assertRaises(calibrate.CalibrationError):
            calibrate.calibrate_bias(puck, quick(RecordingReporter(answers=[False])))

    def test_gain(self):
        puck = SimPuck()
        res = calibrate.calibrate_gain(puck, quick(RecordingReporter()))
        self.assertAlmostEqual(res['beta_gain'] / 4096.0, SimPuck.GAIN_RATIO, places=2)
        self.assertEqual(puck.get('Beta', 'Gainfactor'), res['beta_gain'])
        self.assertEqual(puck.get('Motor', 'ud'), 0)

    def test_gain_dwell_scale_shortens_sleep(self):
        # A probe that raised i_cal to the sense floor (p4sysid.probe) passes
        # a smaller dwell_scale so Gain's per-step hold -- and so its
        # I^2Rt -- shrinks to match, down to GAIN_STEP_DWELL_MIN_S.
        class SpySleep(RecordingReporter):
            def __init__(self):
                super().__init__()
                self.slept = []

            def sleep(self, seconds):
                self.slept.append(seconds)

        rep = SpySleep()
        puck = SimPuck()
        calibrate.calibrate_gain(puck, rep, dwell_scale=0.5)
        scaled = calibrate.GAIN_STEP_DWELL_S * 0.5
        steps = [s for s in rep.slept if abs(s - scaled) < 1e-9]
        self.assertEqual(len(steps), calibrate.GAIN_FIT_STEPS)
        self.assertGreater(scaled, calibrate.GAIN_STEP_DWELL_MIN_S)

        full = SpySleep()
        calibrate.calibrate_gain(SimPuck(), full)       # dwell_scale=1.0
        self.assertIn(calibrate.GAIN_STEP_DWELL_S, full.slept)

    def test_gain_no_current_restores(self):
        puck = SimPuck()
        puck.hook_read('Motor', 'id', lambda: 0)
        puck.set('Beta', 'Gainfactor', 4000)
        with self.assertRaises(calibrate.CalibrationError):
            calibrate.calibrate_gain(puck, quick(RecordingReporter()))
        self.assertEqual(puck.get('Beta', 'Gainfactor'), 4000)

    def test_ezero(self):
        puck = SimPuck()
        rep = quick(RecordingReporter())
        res = calibrate.calibrate_ezero(puck, rep)
        self.assertEqual(res['e_polarity'], SimPuck.POLARITY)
        self.assertEqual(puck.get('Calibration', 'e_zero'), SimPuck.E_ZERO)
        self.assertEqual(puck.get('SetModeOfOperation'), 0)

    def test_ezero_stalled_stores_nothing(self):
        puck = SimPuck(stuck=True)
        with self.assertRaises(calibrate.CalibrationError):
            calibrate.calibrate_ezero(puck, quick(RecordingReporter()))
        self.assertEqual(puck.get('Calibration', 'e_zero'), 0)

    def test_all_in_order(self):
        puck = SimPuck()
        rep = quick(RecordingReporter())
        res = calibrate.calibrate_all(puck, rep, settle_s=0)
        self.assertEqual(list(res), ['encoder-test', 'bias', 'gain', 'ezero'])

    def test_ramp_applies_before_measuring(self):
        """A stale id reading from the previous step must not end the ramp at ud 0."""
        puck = SimPuck()
        puck.hook_read('Motor', 'id', lambda: 1000 if puck.get('Motor', 'ud') == 0 else 0)
        self.assertGreater(calibrate.ramp_to_calibration_current(puck, quick(Reporter())), 0)


class TestCalibrateMenuSettings(unittest.TestCase):
    """puckutility's calibrate menu runs the same steps with its settings."""

    def saves(self, puck):
        return [v for k, v in puck.writes if k == puck.key('Save', 'Single')]

    def test_bias_menu_settings(self):
        puck = SimPuck()
        reads = []
        puck.hook_read('Alpha', 'Filtered', lambda: reads.append(1) or 2048 * 16)
        res = calibrate.calibrate_bias(puck, quick(RecordingReporter()),
                                       **calibrate.BIAS_MENU_QUICK)
        self.assertEqual(len(reads), calibrate.BIAS_MENU['samples'])
        self.assertEqual(puck.get('Alpha', 'Bias'), 2048 * 16)
        self.assertEqual(puck.get('Motor', 'uq'), 0)
        self.assertIn('previous_alpha_bias', res)

    def test_bias_latches_the_reference_first(self):
        puck = SimPuck()
        puck.values[calibrate.REF_CAL] = 0
        puck.values[calibrate.REF_READING] = 24260
        res = calibrate.calibrate_bias(puck, quick(RecordingReporter()),
                                       **calibrate.BIAS_MENU_QUICK)
        self.assertEqual(res['ref_cal'], 24260)
        self.assertEqual(puck.values[calibrate.REF_CAL], 24260)
        first_filt = puck.reads.index(puck.key('Alpha', 'Filtered'))
        self.assertLess(puck.reads.index(calibrate.REF_READING), first_filt)
        self.assertIn(0x300909, self.saves(puck))

    def test_bias_without_reference_object(self):
        res = calibrate.calibrate_bias(SimPuck(), quick(RecordingReporter()),
                                       **calibrate.BIAS_MENU_QUICK)
        self.assertIsNone(res['ref_cal'])

    def test_latch_ref_cal_averages(self):
        puck = SimPuck()
        puck.values[calibrate.REF_CAL] = 0
        vals = iter([100, 102] * 100)
        puck.read_hooks[calibrate.REF_READING] = lambda: next(vals)
        self.assertEqual(calibrate.latch_ref_cal(puck, lambda s: None, 0.1), 101)

    def test_bias_band_is_the_firmware_window(self):
        # 101 counts off: outside the firmware's +-100, for both settings.
        for kw in ({}, calibrate.BIAS_MENU):
            puck = SimPuck(bias=((2048 + 101) * 16, 2048 * 16))
            with self.assertRaises(calibrate.CalibrationDeclined):
                calibrate.calibrate_bias(
                    puck, quick(RecordingReporter(answers=[False])), **kw)
            res = calibrate.calibrate_bias(SimPuck(bias=((2048 + 99) * 16, 2048 * 16)),
                                           quick(RecordingReporter()), **kw)
            self.assertTrue(res['ok'])

    def test_isense_window(self):
        puck = SimPuck()
        puck.set('Alpha', 'Bias', 2048 * 16)
        puck.set('Beta', 'Bias', (2048 + 100) * 16)
        puck.set('Alpha', 'Gainfactor', 4096)
        puck.set('Beta', 'Gainfactor', 4096 + 410)
        self.assertEqual(calibrate.isense_window(puck), (True, []))
        puck.set('Beta', 'Gainfactor', 4096 - 411)
        self.assertFalse(calibrate.isense_window(puck)[0])
        puck.set('Beta', 'Gainfactor', 0)          # an erased board
        ok, problems = calibrate.isense_window(puck)
        self.assertFalse(ok)
        self.assertIn('beta gain factor 0', problems[0])
        puck.set('Beta', 'Gainfactor', 4096)
        puck.set('Alpha', 'Bias', (2048 - 101) * 16)
        self.assertFalse(calibrate.isense_window(puck)[0])

    def test_gain_newton_ramp(self):
        puck = SimPuck()
        res = calibrate.calibrate_gain(puck, quick(RecordingReporter()),
                                       **calibrate.GAIN_MENU)
        self.assertAlmostEqual(res['beta_gain'] / 4096.0, SimPuck.GAIN_RATIO, places=2)
        self.assertEqual(res['previous_beta_gain'], 4096)
        self.assertIn(((0x3009 << 8) | 6), self.saves(puck))
        self.assertEqual(puck.get('Motor', 'ud'), 0)

    def test_newton_ramp_steps_are_capped_and_few(self):
        puck = SimPuck()
        puck.set('SetModeOfOperation', None, 12)
        uds = []
        puck.hook_write('Motor', 'ud', uds.append)
        ud = calibrate.ramp_to_calibration_current(puck, quick(Reporter()), newton=True)
        # 1 A at ud 1000: i_cal 1000 mA is reached at ud >= 1000.
        self.assertGreaterEqual(ud, 1000)
        self.assertLess(len(uds), 10)
        steps = [b - a for a, b in zip([0] + uds, uds)]
        self.assertTrue(all(s <= max(calibrate.NEWTON_FIRST_STEP,
                                     calibrate.NEWTON_STEP_MAX) for s in steps))
        # It starts small: a big first step overshot a low-R winding 10x.
        self.assertEqual(uds[0], calibrate.NEWTON_FIRST_STEP)
        self.assertLess(ud, 1300)

    def test_gain_out_of_bounds_declined_restores(self):
        puck = SimPuck()
        puck.GAIN_RATIO = 1.3
        puck.set('Beta', 'Gainfactor', 4000)
        with self.assertRaises(calibrate.CalibrationDeclined):
            calibrate.calibrate_gain(puck, quick(RecordingReporter(answers=[False])))
        self.assertEqual(puck.get('Beta', 'Gainfactor'), 4000)

    def test_ezero_quick_steps(self):
        puck = SimPuck()
        thetas = []
        puck.hook_write('Theta_e', None, thetas.append)
        res = calibrate.calibrate_ezero(puck, quick(RecordingReporter()),
                                        steps=calibrate.EZERO_QUICK_STEPS)
        self.assertEqual(puck.get('Calibration', 'e_zero'), SimPuck.E_ZERO)
        self.assertIn('previous_polarity', res)
        # 8 steps per electrical cycle: one revolution plus a lead, each way.
        pp = SimPuck.POLES // 2
        self.assertEqual(len(thetas) - 1, 2 * (4 + pp * 8))

    def test_clear_slope(self):
        puck = SimPuck()
        puck.values[(0x3008, 7)] = 5
        puck.values[(0x3009, 7)] = 6
        calibrate.clear_slope(puck)
        self.assertEqual((puck.values[(0x3008, 7)], puck.values[(0x3009, 7)]), (0, 0))
        self.assertEqual(self.saves(puck), [(0x3008 << 8) | 7, (0x3009 << 8) | 7])

    def test_deenergise_clear_fault(self):
        puck = SimPuck()
        puck.set('Motor', 'ud', 900)
        calibrate.deenergise(puck, settle_s=0, clear_fault=True)
        self.assertEqual(puck.get('Motor', 'ud'), 0)
        self.assertEqual(puck.get('ControlWord'), 0x80)

    def test_deenergise_shuts_down(self):
        # 4.3.x stays Operation Enabled in IDLE without it.
        puck = SimPuck()
        calibrate.deenergise(puck, settle_s=0)
        self.assertEqual(puck.get('ControlWord'), 0x06)


class TestUserDirection(unittest.TestCase):
    """0x607E (DS402) on current firmware, 0x3013,3 on older firmware."""

    def puck(self, path, legacy=False):
        puck = FakeNode(5)
        if legacy:
            puck.values[(0x3013, 3)] = b'\xff'
        puck.values[(0x607E, 0)] = 0xC0
        puck.set('EncoderConfig', 'Resolution', 4096)
        puck.set('Save', 'Single', 0)
        it = iter(path)
        puck.hook_read('PositionFeedback', None, lambda: next(it))
        return puck

    def saves(self, puck):
        return [v for k, v in puck.writes if k == puck.key('Save', 'Single')]

    def test_turned_negative(self):
        puck = self.puck([1000, 990, 400])
        res = calibrate.set_user_direction(puck, quick(RecordingReporter()))
        self.assertEqual((res['user_polarity'], res['previous']), (-1, -1))
        self.assertEqual(puck.values[(0x607E, 0)], 0xC0)
        self.assertEqual(self.saves(puck), [0x607E << 8])

    def test_turned_positive(self):
        puck = self.puck([0, 600])
        res = calibrate.set_user_direction(puck, quick(RecordingReporter()))
        self.assertEqual(res['user_polarity'], 1)
        self.assertEqual(puck.values[(0x607E, 0)], 0)

    def test_timeout_restores(self):
        puck = self.puck([0] * 100)
        with self.assertRaises(calibrate.CalibrationError):
            calibrate.set_user_direction(puck, quick(RecordingReporter()),
                                         poll_s=0, timeout_s=-1)
        self.assertEqual(puck.values[(0x607E, 0)], 0xC0)
        self.assertEqual(self.saves(puck), [])

    def test_legacy_firmware_uses_3013_3(self):
        puck = self.puck([0, 600], legacy=True)
        res = calibrate.set_user_direction(puck, quick(RecordingReporter()))
        self.assertEqual((res['user_polarity'], res['previous']), (1, -1))
        self.assertEqual(puck.values[(0x3013, 3)], b'\x01')
        self.assertEqual(puck.values[(0x607E, 0)], 0xC0)    # untouched
        self.assertEqual(self.saves(puck), [(0x3013 << 8) | 3])

    def test_polarity_sign(self):
        self.assertEqual([calibrate.polarity_sign(v) for v in (0, 0xC0, 0x80)],
                         [1, -1, -1])


class FakeSession:
    BOOT_S = 0
    REBOOT_TIMEOUT_S = 0.2

    def __init__(self, nodes):
        self.nodes = {n.id: n for n in nodes}
        self.found_ids = []                 # not scanned yet
        self.node = None
        self.port = 'fake0'
        self.nmt = []
        self.scans = 0
        self.probes = []

    def scan(self):
        self.scans += 1
        self.found_ids = sorted(self.nodes)
        return self.found_ids

    def probe(self, node_id):
        self.probes.append(node_id)
        return node_id in self.nodes

    def add_node(self, node_id):
        if node_id not in self.nodes:
            raise KeyError(node_id)
        return self.nodes[node_id]

    def _forget(self, node_id):
        pass

    def send_nmt(self, command, node_id):
        self.nmt.append((command, node_id))
        node = self.nodes.pop(node_id)
        node.id = node.values[node.key('NetCfg')]
        self.nodes[node.id] = node

    def set_sync_rate(self, hz):
        pass

    def reset_node(self, node_id):
        self.nmt.append((0x81, node_id))

    def select_node(self, node_id):
        self.node = self.nodes[node_id]
        return self.node

    def connect(self, port, fd=None):
        self.port = port

    def disconnect(self):
        pass


class TestOps(unittest.TestCase):
    def puck(self, node_id):
        node = FakeNode(node_id)
        node.set('NetCfg', None, node_id)
        node.values[(0x1000, 0)] = 0x20192
        for index, base in ops.config_csv.PDO_COB_BASES.items():
            node.values[(index, 1)] = base | node_id
        return node

    def test_set_id(self):
        session = FakeSession([self.puck(5)])
        rep = quick(RecordingReporter())
        self.assertTrue(ops.set_id(session, 5, 9, rep))
        node = session.nodes[9]
        self.assertEqual(node.values[(0x1800, 1)], 0x189)
        self.assertEqual(session.nmt, [(0x81, 5)])
        self.assertEqual((session.scans, session.probes), (0, [5, 9]))
        self.assertEqual(session.found_ids, [])     # no scan to keep current

    def test_set_id_keeps_a_scanned_list_current(self):
        session = FakeSession([self.puck(5)])
        session.scan()
        ops.set_id(session, 5, 9, quick(RecordingReporter()))
        self.assertEqual(session.found_ids, [9])

    def test_set_id_of_a_missing_node_says_so_without_a_scan(self):
        session = FakeSession([self.puck(5)])
        with self.assertRaisesRegex(ops.OperationError, 'node 7 not found'):
            ops.set_id(session, 7, 9)
        self.assertEqual(session.scans, 0)

    def test_set_id_refuses_taken(self):
        session = FakeSession([self.puck(5), self.puck(9)])
        with self.assertRaises(ops.OperationError):
            ops.set_id(session, 5, 9)

    def factory_puck(self, node_id):
        """Configured at node 127, re-IDed by a tool that left the PDOs."""
        node = cia_cob_ids(self.puck(node_id))
        for index, base in ops.config_csv.PDO_COB_BASES.items():
            node.values[(index, 1)] = base | 127
        node.values[(0x1801, 1)] = 0x300 | 22    # someone's cross-link
        return node

    def test_predefined_fixes_this_id_without_a_reboot(self):
        session = FakeSession([self.factory_puck(13)])
        rep = quick(RecordingReporter())
        changes = ops.pdo_id_changes(session, 13)
        self.assertEqual(len(changes), 7)
        self.assertTrue(ops.set_id(session, 13, 13, rep, pdo_ids='predefined'))
        node = session.nodes[13]
        self.assertEqual(node.values[(0x1800, 1)], 0x18D)
        self.assertEqual(node.values[(0x1403, 1)], 0x50D)
        self.assertEqual(node.values[(0x1801, 1)], 0x316)
        self.assertEqual(session.nmt, [])
        self.assertTrue(any(k[0] == 0x1010 for k, _ in node.writes))

    def test_predefined_with_a_new_id(self):
        session = FakeSession([self.factory_puck(13)])
        self.assertTrue(ops.set_id(session, 13, 14, quick(RecordingReporter()),
                                   pdo_ids='predefined'))
        node = session.nodes[14]
        self.assertEqual(node.values[(0x1400, 1)], 0x20E)
        self.assertEqual(session.nmt, [(0x81, 13)])

    def stale_puck(self, node_id, stale):
        """Re-IDed from *stale* by a path that left every PDO on the old
        node's predefined COB-IDs (node 2 with node 5's, 2026-12-02)."""
        node = cia_cob_ids(self.puck(node_id))
        for index, base in ops.config_csv.PDO_COB_BASES.items():
            node.values[(index, 1)] = base | stale
        node.values[(0x1801, 1)] = 0x300 | 22    # someone's cross-link
        return node

    def test_predefined_moves_another_nodes_predefined_ids(self):
        session = FakeSession([self.stale_puck(2, 5)])
        changes = ops.pdo_id_changes(session, 2)
        self.assertEqual(len(changes), 7)
        self.assertTrue(ops.set_id(session, 2, 2, quick(RecordingReporter()),
                                   pdo_ids='predefined'))
        node = session.nodes[2]
        self.assertEqual(node.values[(0x1400, 1)], 0x202)
        self.assertEqual(node.values[(0x1803, 1)], 0x482)
        self.assertEqual(node.values[(0x1801, 1)], 0x316)    # cross-link kept

    def test_follow_leaves_another_nodes_predefined_ids(self):
        session = FakeSession([self.stale_puck(2, 5)])
        ops.set_id(session, 2, 9, quick(RecordingReporter()))
        self.assertEqual(session.nodes[9].values[(0x1400, 1)], 0x205)

    def test_follow_leaves_node_127s(self):
        session = FakeSession([self.factory_puck(13)])
        ops.set_id(session, 13, 14, quick(RecordingReporter()))
        self.assertEqual(session.nodes[14].values[(0x1800, 1)], 0x1FF)

    def test_set_id_on_a_strict_node(self):
        session = FakeSession([cia_cob_ids(self.puck(5))])
        self.assertTrue(ops.set_id(session, 5, 9, quick(RecordingReporter())))
        self.assertEqual(session.nodes[9].values[(0x1803, 1)], 0x489)

    def test_set_id_of_an_operational_507_puck_goes_through_pre_op(self):
        node = pre_op_only(self.puck(5))
        session = FakeSession([node])
        self.assertTrue(ops.set_id(session, 5, 9, quick(RecordingReporter())))
        self.assertEqual(node.nmt_commands[0], 0x80)
        self.assertIn(((0x21B0, 0), 9), node.writes)

    def test_unknown_pdo_mode(self):
        session = FakeSession([self.puck(5)])
        with self.assertRaises(ops.OperationError):
            ops.set_id(session, 5, 5, pdo_ids='bogus')

    def test_flash_refuses_golden(self):
        with self.assertRaises(ops.OperationError):
            ops.flash(FakeSession([]), 5, '/fw/P4-42-GOLDEN.bin')


class KeyedSerial:
    """0x1018,4 as 4.3.5 / 5.0.5 hold it: the key unlocks one write."""

    def __init__(self, node, serial=0xFFFFFFFF):
        self.node, self.unlocked, self.value = node, False, serial
        node.values[(0x1018, 4)] = serial
        node.hook_write(0x1018, 4, self.write)

    def write(self, value):
        if value == ops.SERIAL_KEY:
            self.unlocked = True
        elif self.unlocked:
            self.value, self.unlocked = value, False
        else:
            self.node.values[(0x1018, 4)] = self.value
            raise SdoAbortedError(0x06010002)
        self.node.values[(0x1018, 4)] = self.value


class TestSerial(unittest.TestCase):
    def puck(self, version=b'5.0.5', keyed=True, serial=0xFFFFFFFF):
        node = FakeNode(5)
        node.values[(0x100A, 0)] = version
        node.values[(0x1010, 5)] = 1
        node.values[(0x1000, 0)] = 0x20192
        if keyed:
            KeyedSerial(node, serial)
        else:
            node.values[(0x1018, 4)] = serial
        return node

    def saves(self, node):
        return [k[1] for k, _ in node.writes if k[0] == 0x1010]

    def test_unset_serials_read_not_set(self):
        self.assertEqual([ops.serial_text(v) for v in (0, 0xFFFFFFFF, None, 1234)],
                         ['0', 'not set', 'unknown', '1234'])
        lines = ops.format_info(dict(node_id=5, firmware='5.0.5', product_code=1,
                                     model='P4-42', serial=0xFFFFFFFF, pwm_hz=None,
                                     bus_voltage_v=None, temperature_c=None))
        self.assertIn('  Serial:       not set', lines)

    def test_read(self):
        session = FakeSession([self.puck(serial=4321)])
        r = ops.serial(session, 5)
        self.assertEqual((r['serial'], r['serial_set'], r['written']), (4321, True, False))
        self.assertEqual(self.saves(session.nodes[5]), [])

    def test_set_writes_the_key_then_the_serial_and_saves_comm(self):
        node = self.puck()
        r = ops.serial(FakeSession([node]), 5, 1234)
        self.assertEqual(r['serial'], 1234)
        self.assertEqual([v for k, v in node.writes if k == (0x1018, 4)],
                         [ops.SERIAL_KEY, 1234])
        self.assertEqual(self.saves(node), [2])          # Comm

    def test_firmware_without_the_key_gets_no_key(self):
        for version in (b'5.0.4', (4 << 24 | 3 << 8 | 3).to_bytes(4, 'little')):
            node = self.puck(version=version, keyed=False)
            ops.serial(FakeSession([node]), 5, 99)
            self.assertEqual([v for k, v in node.writes if k == (0x1018, 4)], [99])

    def test_a_lock_the_version_did_not_predict_gets_the_key(self):
        node = self.puck(version=b'5.0.4', keyed=True)
        self.assertEqual(ops.serial(FakeSession([node]), 5, 77)['serial'], 77)

    def test_key_by_version(self):
        from p4core import firmware
        for text, keyed in ((b'4.3.4', False), (b'4.3.5', True), (b'5.0.0', False),
                            (b'5.0.4', False), (b'5.0.5', True), (b'5.1.0', True)):
            node = FakeNode(5)
            node.values[(0x100A, 0)] = text
            self.assertEqual(firmware.serial_key(node), keyed, text)

    def test_zero_is_a_serial(self):
        node = self.puck()
        r = ops.serial(FakeSession([node]), 5, 0)
        self.assertEqual((r['serial'], r['serial_set'], r['written']), (0, True, True))
        self.assertEqual([v for k, v in node.writes if k == (0x1018, 4)],
                         [ops.SERIAL_KEY, 0])

    def test_unset_values_are_refused(self):
        for bad in (0xFFFFFFFF, -1, 1 << 32):
            node = self.puck()
            with self.assertRaises(ops.OperationError):
                ops.serial(FakeSession([node]), 5, bad)
            self.assertEqual(node.writes, [])

    def test_cli(self):
        parser, sub = cli.make_parser('t', 'test')
        cli.add_common_commands(sub)
        node = self.puck()
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = cli.main(parser, ['--json', '-y', 'serial', '--id', '5', '--set', '0x10'],
                            session_factory=lambda: FakeSession([node]))
        self.assertEqual(code, cli.EXIT_OK)
        import json
        self.assertEqual(json.loads(out.getvalue()),
                         dict(node_id=5, serial=16, serial_set=True, written=True))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            cli.main(parser, ['serial', '--id', '5'],
                     session_factory=lambda: FakeSession([self.puck()]))
        self.assertEqual(out.getvalue(), 'node 5: serial not set\n')


class TestProbe(unittest.TestCase):
    """Session.probe: one 0x1000 upload, the node dropped again if absent."""

    def session(self, answers):
        from p4core.session import Session

        class Net(dict):
            def add_node(self, node_id, eds):
                node = mock.Mock(id=node_id)
                if node_id in answers:
                    node.sdo.upload.return_value = b'\x92\x01\x02\x00'
                else:
                    node.sdo.upload.side_effect = SdoCommunicationError('timeout')
                self[node_id] = node
                return node

        s = Session()
        s.network = Net()
        return s

    def test_an_answering_node(self):
        s = self.session({5})
        self.assertTrue(s.probe(5))
        s.network[5].sdo.upload.assert_called_once_with(0x1000, 0)
        self.assertEqual(s.found_ids, [])

    def test_a_silent_node_is_not_left_on_the_network(self):
        s = self.session({5})
        self.assertFalse(s.probe(7))
        self.assertNotIn(7, s.network)


class TestCli(unittest.TestCase):
    def parser(self):
        parser, sub = cli.make_parser('t', 'test')
        cli.add_common_commands(sub)
        return parser

    def test_options_before_or_after_the_command(self):
        p = self.parser()
        a = p.parse_args(['--can', 'can3', 'info', '--id', '5'])
        self.assertEqual((a.can, a.node_id), ('can3', 5))
        a = p.parse_args(['--id', '5', 'config', 'load', 'x.csv', '--no-save'])
        self.assertEqual((a.node_id, a.csv, a.no_save), (5, 'x.csv', True))

    def test_main_runs_set_id(self):
        session = FakeSession([TestOps().puck(5)])
        code = cli.main(self.parser(), ['-q', 'set-id', '12'],
                        session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_OK)
        self.assertIn(12, session.nodes)

    def test_set_id_pdo_ids_predefined_asks(self):
        session = FakeSession([TestOps().factory_puck(13)])
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            code = cli.main(self.parser(), ['set-id', '--id', '13',
                                            '--pdo-ids', 'predefined'],
                            session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_FAILED)          # no --yes, no tty
        self.assertIn('TPDO1 0x1800,1: 0x1FF -> 0x18D', out.getvalue())
        self.assertEqual(session.nodes[13].values[(0x1800, 1)], 0x1FF)
        code = cli.main(self.parser(), ['-q', '-y', 'set-id', '--id', '13',
                                        '--pdo-ids', 'predefined'],
                        session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_OK)
        self.assertEqual(session.nodes[13].values[(0x1800, 1)], 0x18D)

    def test_set_id_needs_a_new_id_unless_predefined(self):
        session = FakeSession([TestOps().puck(5)])
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            code = cli.main(self.parser(), ['set-id', '--id', '5'],
                            session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_USAGE)

    def test_an_id_asks_that_node_only(self):
        session = FakeSession([TestOps().puck(5), TestOps().puck(6)])
        code = cli.main(self.parser(), ['-q', 'reset', '--id', '6'],
                        session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_OK)
        self.assertEqual((session.scans, session.probes), (0, [6]))

    def test_an_id_that_does_not_answer_is_not_found(self):
        session = FakeSession([TestOps().puck(5)])
        err = io.StringIO()
        with contextlib.redirect_stdout(err), contextlib.redirect_stderr(err):
            code = cli.main(self.parser(), ['reset', '--id', '7'],
                            session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_NO_DEVICE)
        self.assertIn('node 7 not found on can0', err.getvalue())
        self.assertEqual(session.scans, 0)

    def test_no_id_or_all_scans(self):
        session = FakeSession([TestOps().puck(5)])
        self.assertEqual(cli.main(self.parser(), ['-q', 'reset'],
                                  session_factory=lambda: session), cli.EXIT_OK)
        self.assertEqual((session.scans, session.probes), (1, []))
        session = FakeSession([TestOps().puck(5), TestOps().puck(6)])
        self.assertEqual(cli.main(self.parser(), ['-q', 'reset', '--all', '--id', '5'],
                                  session_factory=lambda: session), cli.EXIT_OK)
        self.assertEqual(session.scans, 1)

    def test_main_needs_id_with_two_pucks(self):
        ops_ = TestOps()
        session = FakeSession([ops_.puck(5), ops_.puck(6)])
        code = cli.main(self.parser(), ['reset'], session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_NO_DEVICE)

    def test_config_check_needs_no_bus(self):
        tmpl = paths.template('P4-42-Blank.csv')
        self.assertEqual(cli.main(self.parser(), ['-q', 'config', 'check', tmpl],
                                  session_factory=None), cli.EXIT_OK)

    def test_config_check_against_another_eds(self):
        # A 5.0 template against the 4.3.5 EDS: rows 4.3.5 lacks warn.
        tmpl = paths.template('P4-42-Blank.csv')
        rep = RecordingReporter()
        args = self.parser().parse_args(['config', 'check', tmpl, '--eds',
                                         paths.data('puck4-4.3.5.eds')])
        ctx = cli.Context(args, rep)
        self.assertEqual(cli._cmd_config_check(ctx), cli.EXIT_OK)
        self.assertTrue(any('not found in EDS' in t for t in rep.texts('note')))

    def test_ab_command_names(self):
        a = self.parser().parse_args(['nv', 'restore', 'f.json', '--force'])
        self.assertEqual((a.file, a.force), ('f.json', True))
        a = self.parser().parse_args(['wipe-nvm', '--no-template'])
        self.assertTrue(a.no_template)
        a = self.parser().parse_args(['version', '--all'])
        self.assertTrue(a.all)
        self.assertEqual(cli._calibration_steps(['ab', 'encoder-offset']),
                         ['bias', 'gain', 'ezero'])
        self.assertEqual(cli._calibration_steps(['offsets', 'gainfactor']),
                         ['bias', 'gain'])

    def test_calibrate_rejects_unknown_step(self):
        session = FakeSession([TestOps().puck(5)])
        code = cli.main(self.parser(), ['-y', 'calibrate', 'bogus'],
                        session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_USAGE)

    def test_an_sdo_abort_is_a_failure_not_a_traceback(self):
        from canopen.sdo.exceptions import SdoAbortedError

        def refuse(ctx):
            raise SdoAbortedError(0x08000022)

        parser, sub = cli.make_parser('t', 'test')
        p = sub.add_parser('boom')
        p.set_defaults(func=refuse)
        session = FakeSession([TestOps().puck(5)])
        err = io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(err):
            code = cli.main(parser, ['boom'], session_factory=lambda: session)
        self.assertEqual(code, cli.EXIT_FAILED)
        self.assertIn('0x08000022', err.getvalue())


if __name__ == '__main__':
    unittest.main()
