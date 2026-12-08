"""p4core.actuator on its own: the steps the open-source apps run, their
order and numbering, the firmware gate, and that nothing here needs p4sysid.
"""
import os
import subprocess
import sys
import unittest
from unittest import mock

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, ROOT)
from p4core.actuator import plans, steps                         # noqa: E402
from p4core.tests.fake import current_node, legacy_node          # noqa: E402

# p4sysid registers its steps into the same tables; without it these are
# the actuator steps alone.
ALONE = ('encoder', 'bias', 'gain', 'winding', 'slope', 'runout',
         'output', 'friction', 'cogging', 'save', 'export')


def _alone(test):
    """Run the module's checks in a child that cannot import p4sysid."""
    code = ('import sys; sys.path.insert(0, %r); sys.modules["p4sysid"] = None\n'
            'import unittest, p4core.tests.test_actuator_plans as t\n'
            'r = unittest.TextTestRunner(verbosity=0).run(\n'
            '    unittest.defaultTestLoader.loadTestsFromName("Alone.%s", t))\n'
            'sys.exit(not r.wasSuccessful())\n') % (ROOT, test)
    return subprocess.run([sys.executable, '-c', code], capture_output=True,
                          text=True, env=dict(os.environ, P4CORE_ALONE='1'))


class TestStandalone(unittest.TestCase):
    """Each Alone check, in a process where p4sysid cannot be imported."""

    def test_alone(self):
        for name in [n for n in dir(Alone) if n.startswith('test_')]:
            with self.subTest(name):
                r = _alone(name)
                self.assertEqual(r.returncode, 0, r.stderr)

    def test_no_p4sysid_import(self):
        here = os.path.join(ROOT, 'p4core', 'actuator')
        for f in sorted(os.listdir(here)):
            if f.endswith('.py'):
                with open(os.path.join(here, f)) as fh:
                    for line in fh:
                        s = line.strip()
                        self.assertFalse(
                            s.startswith(('import p4sysid', 'from p4sysid')),
                            '{}: {}'.format(f, s))


@unittest.skipUnless(os.environ.get('P4CORE_ALONE'), 'run by TestStandalone')
class Alone(unittest.TestCase):
    def test_steps(self):
        self.assertEqual(steps.STEP_KEYS, ALONE)

    def test_numbered(self):
        # Stage order: the sense first, then what drives measured current.
        got = [(st.key, stage)
               for _, stage, st in plans.numbered(plans.ACTUATOR_ALL)]
        self.assertEqual(got, [('encoder', 1), ('bias', 1), ('gain', 2),
                               ('winding', 3), ('slope', 3),
                               ('runout', 4), ('output', 4), ('friction', 4),
                               ('cogging', 4)])

    def test_default_is_the_first_four_numbered_steps(self):
        # The menus number the default 1-4 and the extended steps 5-9, both
        # by stage and in run order.
        self.assertEqual(plans.ACTUATOR,
                         ('encoder', 'bias', 'gain', 'winding'))
        self.assertEqual(plans.EXTENDED,
                         ('slope', 'runout', 'output', 'friction', 'cogging'))
        self.assertEqual(plans.title('slope'), 'Current-sense slope and fold')
        self.assertEqual(plans.canonical('fold'), 'slope')
        self.assertEqual(plans.run_order(plans.ACTUATOR_ALL),
                         list(plans.ACTUATOR_ALL))
        staged = [st.key for _, _, st in plans.numbered(plans.ACTUATOR_ALL)]
        self.assertEqual(staged, list(plans.ACTUATOR_ALL))

    def test_plans(self):
        self.assertEqual(plans.PLANS['actuator'][1], plans.ACTUATOR)
        self.assertEqual(plans.PLANS['extended'][1], plans.ACTUATOR_ALL)
        self.assertEqual(plans.PLANS['extended'][0], 'Extended Calibration')

    def test_run_order(self):
        self.assertEqual(plans.run_order(['cogging', 'bias', 'runout']),
                         ['bias', 'runout', 'cogging'])

    def test_aliases(self):
        self.assertEqual(plans.canonical('enczero'), 'winding')
        self.assertEqual(plans.canonical('runout-table'), 'runout')
        for name in ('drag', 'friction_ff', 'friction-ff'):
            self.assertEqual(plans.canonical(name), 'friction')
        with self.assertRaises(plans.PlanError):
            plans.canonical('velocity_refine')

    def test_ab_names(self):
        self.assertEqual(plans.canonical('offsets'), 'bias')
        self.assertEqual(plans.canonical('gainfactor'), 'gain')
        self.assertEqual(plans.canonical('encoder-offset'), 'winding')

    def test_expand_groups_once_in_run_order(self):
        self.assertEqual(plans.expand(['ab']), ['bias', 'gain', 'winding'])
        self.assertEqual(plans.expand(['ezero', 'encoder-offset', 'offsets']),
                         ['bias', 'winding'])
        with self.assertRaises(plans.PlanError):
            plans.expand(['ab', 'nonsense'])

    def test_current_firmware_runs_every_step(self):
        # A K64 runs them all; an STM32 has no output encoder (0x3033).
        k64 = current_node()
        k64.values[(0x3033, 1)] = b'\0'
        self.assertEqual(plans.available_keys(k64, plans.ACTUATOR_ALL),
                         plans.ACTUATOR_ALL)
        self.assertEqual(plans.available_keys(current_node(),
                                              plans.ACTUATOR_ALL),
                         tuple(k for k in plans.ACTUATOR_ALL if k != 'output'))

    def test_legacy_firmware_runs_the_board_steps(self):
        node = legacy_node()
        self.assertEqual(plans.available_keys(node, plans.ACTUATOR),
                         ('encoder', 'bias', 'gain', 'winding'))
        self.assertIn('needs firmware', plans.unavailable(node, 'cogging'))


class TestRegister(unittest.TestCase):
    def test_unplaced_step_is_refused(self):
        extra = steps.Step('extra', 'Tune', 'Extra', lambda dev: '',
                           lambda s: 'ok')
        with self.assertRaises(ValueError):
            steps.register([extra], steps.STEP_KEYS)


class TestSummaryText(unittest.TestCase):
    """The summary reads in a dialog's proportional font: no column
    alignment, one duration format."""

    def session(self):
        s = mock.Mock()
        s.results = {
            'encoder': {'status': 'pass', 'detail': 'filter 0x90',
                        'seconds': 41.2},
            'friction': {'status': 'warn', 'detail': 'J 1e-6', 'seconds': 125},
            'cogging': {'status': 'fail', 'detail': 'boom', 'seconds': 700},
        }
        return s

    def test_format(self):
        text = plans.summary_text(self.session(),
                                  ('encoder', 'friction', 'cogging'))
        lines = text.splitlines()
        self.assertTrue(lines[0].endswith('PASS (41 s)'))
        self.assertEqual(lines[1], '      filter 0x90')
        self.assertIn('WARN (2 min 05 s)', text)
        self.assertIn('FAIL (11 min 40 s)', text)
        self.assertEqual(lines[-1], 'Total: 14 min 26 s')
        self.assertNotIn('  PASS', text)      # no padding columns

    def test_duration(self):
        self.assertEqual(plans.duration(0.4), '0 s')
        self.assertEqual(plans.duration(59.6), '1 min 00 s')
        self.assertEqual(plans.duration(3600), '60 min 00 s')


if __name__ == '__main__':
    unittest.main()
