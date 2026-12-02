"""A 4.4.0 P4-37 in the field (2026-11-04) has 0x3015,1 but no 0x3004 capture
buffer: the winding step must take the SDO field sweep, not fail on capture."""
import os
import sys
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from p4core.actuator import device  # noqa: E402


class _Entry:
    def __init__(self, present):
        self.present = present

    @property
    def raw(self):
        if not self.present:
            raise RuntimeError('SDO abort 0x06020000')
        return 0


class _Sdo:
    def __init__(self, present):
        self.present = present

    def __getitem__(self, idx):
        return mock.MagicMock(__getitem__=lambda _s, sub: _Entry((idx, sub) in self.present))


class CaptureSupportTest(unittest.TestCase):
    def _dev(self, present):
        dev = device.P4Drive.__new__(device.P4Drive)
        dev.node = mock.Mock(sdo=_Sdo(present))
        dev._capture_has_channels = lambda: True
        return dev

    def test_4_4_without_capture_buffer(self):
        dev = self._dev({(0x3015, 1)})
        self.assertFalse(dev.has_capture_support())

    def test_5_0_with_capture(self):
        dev = self._dev({(0x3004, 1), (0x3004, 7), (0x3015, 1)})
        self.assertTrue(dev.has_capture_support())


if __name__ == '__main__':
    unittest.main()
