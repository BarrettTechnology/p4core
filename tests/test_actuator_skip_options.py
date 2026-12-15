"""Session(tune_encoder_filter=False, fold=False): the encoder step leaves
0x3013,6 as configured and the slope step folds nothing (Puck Utility and
P4 Checkout skip both, 2026-12-15)."""
import types
import unittest
from unittest import mock

from p4core.actuator import steps


def _session(**kw):
    s = types.SimpleNamespace(ctx={}, dev=types.SimpleNamespace(node=object()),
                              rep=mock.Mock(), **kw)
    return s


class TestSkipOptions(unittest.TestCase):

    def test_session_defaults_keep_both(self):
        dev = types.SimpleNamespace(_log=print)
        with mock.patch.object(steps.commission, '_Report'):
            s = steps.Session(dev)
        self.assertTrue(s.tune_encoder_filter)
        self.assertTrue(s.fold)
        with mock.patch.object(steps.commission, '_Report'):
            s = steps.Session(dev, tune_encoder_filter=False, fold=False)
        self.assertFalse(s.tune_encoder_filter)
        self.assertFalse(s.fold)

    def test_encoder_not_tuned(self):
        s = _session(tune_encoder_filter=False)
        plan = dict(encoder='MA735', current=0x90, target=0x50)
        with mock.patch('p4core.firmware.legacy', return_value=False), \
             mock.patch.object(steps, '_encoder_filter') as tune, \
             mock.patch('p4core.actuator.encfilter.plan', return_value=plan), \
             mock.patch('p4core.actuator.encfilter.spread_limit',
                        return_value=9) as lim, \
             mock.patch('p4core.actuator.enctest.test_encoder',
                        return_value={'spread': 3}):
            out = steps._r_encoder(s)
        tune.assert_not_called()
        lim.assert_called_once_with('MA735', 0x90, mock.ANY)
        self.assertIn('not tuned', out)
        self.assertIn('spread 3 ct (limit 9)', out)

    def test_encoder_tuned_by_default(self):
        s = _session()
        plan = dict(encoder='MA735', current=0x90, target=0x50)
        with mock.patch('p4core.firmware.legacy', return_value=False), \
             mock.patch.object(steps, '_encoder_filter',
                               return_value=(plan, 'filter 0x50')) as tune, \
             mock.patch('p4core.actuator.encfilter.spread_limit',
                        return_value=9) as lim, \
             mock.patch('p4core.actuator.enctest.test_encoder',
                        return_value={'spread': 3}):
            steps._r_encoder(s)
        tune.assert_called_once()
        lim.assert_called_once_with('MA735', 0x50, mock.ANY)

    def test_slope_without_fold(self):
        for fold, calls in ((False, 0), (True, 1)):
            s = _session(fold=fold)
            s.ctx['slope'] = {}
            with mock.patch.object(steps, '_slope_sweep', return_value='kA 0'), \
                 mock.patch.object(steps, '_fold_offset',
                                   return_value='fold') as f:
                out = steps._r_slope(s)
            self.assertEqual(f.call_count, calls)
            if not fold:
                self.assertEqual(out, 'kA 0; fold skipped')


if __name__ == '__main__':
    unittest.main()
