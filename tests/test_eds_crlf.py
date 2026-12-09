"""Every EDS p4core ships is CRLF (as stm32 scripts/check_eds_crlf.py)."""
import glob
import os
import unittest

DATA = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'data')


def bad_lines(data):
    """1-based numbers of the lines not ending in exactly one CRLF."""
    lines = data.split(b'\n')
    out = [n for n, line in enumerate(lines[:-1], 1)
           if not line.endswith(b'\r') or b'\r' in line[:-1]]
    if lines[-1]:
        out.append(len(lines))
    return out


class TestEdsCrlf(unittest.TestCase):
    def test_every_eds_is_crlf(self):
        files = sorted(glob.glob(os.path.join(DATA, '*.eds')))
        self.assertTrue(files)
        for path in files:
            with open(path, 'rb') as f:
                bad = bad_lines(f.read())
            self.assertEqual(bad[:5], [], os.path.basename(path))

    def test_bad_lines(self):
        self.assertEqual(bad_lines(b'a\r\nb\r\n'), [])
        self.assertEqual(bad_lines(b'a\r\nb\n'), [2])
        self.assertEqual(bad_lines(b'a\r\nb'), [2])
        self.assertEqual(bad_lines(b'a\rb\r\n'), [1])


if __name__ == '__main__':
    unittest.main()
