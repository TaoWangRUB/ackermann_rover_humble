#!/usr/bin/env python3
"""Tests of rplidar_info.py (which RPLidar, at which baud rate) against a fake
lidar: no serial port, no pyserial.

    python3 -m unittest discover -s scripts/rover_units/tests -v
"""
import contextlib
import io
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import rplidar_info as ri  # noqa: E402


def descriptor(length, kind, mode=0):
    return bytes([0xA5, 0x5A]) + struct.pack('<I', length | (mode << 30)) + bytes([kind])


def info_answer(model=0x18, fw=(1, 29), hardware=7, serial=bytes(range(16))):
    return descriptor(20, 0x04) + bytes([model, fw[1], fw[0], hardware]) + serial


def health_answer(status=0, error=0):
    return descriptor(3, 0x06) + struct.pack('<BH', status, error)


class FakeLidar(object):
    """A port at `baud` to a lidar that answers only at `answers_at`."""

    def __init__(self, baud, answers_at, model=0x18, health=(0, 0)):
        self.baud, self.answers_at, self.model, self.health = baud, answers_at, model, health
        self.written = []
        self.pending = b''
        self.closed = False

    def reset_input_buffer(self):
        self.pending = b''

    def write(self, data):
        self.written.append(bytes(data))
        if self.baud != self.answers_at:
            self.pending += b'\x00\xff'     # line noise at the wrong rate
        elif data == bytes([0xA5, 0x50]):
            self.pending += info_answer(self.model)
        elif data == bytes([0xA5, 0x52]):
            self.pending += health_answer(*self.health)

    def read(self, n):
        out, self.pending = self.pending[:n], self.pending[n:]
        return out

    def close(self):
        self.closed = True


class ModelNames(unittest.TestCase):
    def test_names_as_the_sdk_makes_them(self):
        self.assertEqual(ri.model_name(0x18), 'A1M8')
        self.assertEqual(ri.model_name(0x28), 'A2M8')
        self.assertEqual(ri.model_name(0x2C), 'A2M12')
        self.assertEqual(ri.model_name(0x31), 'A3M1')
        self.assertEqual(ri.model_name(0x41), 'C1M1')
        self.assertEqual(ri.model_name(0x61), 'S1M1')
        self.assertEqual(ri.model_name(0x71), 'S2M1')
        self.assertEqual(ri.model_name(0x91), 'T1M1')

    def test_descriptor(self):
        self.assertEqual(ri.parse_descriptor(descriptor(20, 0x04)), (20, 0, 0x04))
        self.assertEqual(ri.parse_descriptor(descriptor(5, 0x81, mode=1)), (5, 1, 0x81))
        self.assertIsNone(ri.parse_descriptor(b'\xa5\x5a\x14\x00'))
        self.assertIsNone(ri.parse_descriptor(b'\x00' * 7))

    def test_info_and_health(self):
        info = ri.parse_info(info_answer(0x2C, fw=(1, 5), hardware=3)[7:])
        self.assertEqual(info['name'], 'A2M12')
        self.assertEqual(info['firmware'], '1.05')
        self.assertEqual(info['hardware'], 3)
        self.assertEqual(info['serial'], '000102030405060708090A0B0C0D0E0F')
        self.assertEqual(ri.parse_health(health_answer(2, 0x8001)[7:]),
                         {'status': 'error', 'error': 0x8001})


class Probe(unittest.TestCase):
    def run_main(self, answers_at, argv=('/dev/fake',), **lidar):
        ports = []

        def open_port(baud):
            ports.append(FakeLidar(baud, answers_at, **lidar))
            return ports[-1]
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = ri.main(list(argv), open_port=open_port)
        return code, out.getvalue(), ports

    def test_finds_the_rate_it_answers_at(self):
        code, out, ports = self.run_main(256000, model=0x2C)
        self.assertEqual(code, 0)
        self.assertEqual([p.baud for p in ports], [115200, 256000])
        self.assertIn('baud=115200 no answer', out)
        self.assertIn('baud=256000 model=A2M12 (0x2c)', out)
        self.assertIn('health=good(error 0)', out)
        self.assertIn('ROVER_LIDAR_BAUD=256000', out)
        self.assertTrue(all(p.closed for p in ports))

    def test_sends_only_stop_info_and_health(self):
        _, _, ports = self.run_main(115200)
        allowed = {bytes([0xA5, 0x25]), bytes([0xA5, 0x50]), bytes([0xA5, 0x52])}
        for port in ports:
            self.assertTrue(set(port.written) <= allowed, port.written)
            self.assertEqual(port.written[0], bytes([0xA5, 0x25]))

    def test_no_answer_at_any_rate(self):
        code, out, ports = self.run_main(1000000)
        self.assertEqual(code, 1)
        self.assertEqual([p.baud for p in ports], list(ri.DEFAULT_BAUDS))
        self.assertIn('no answer at 115200, 256000, 460800 baud', out)

    def test_given_rates_only(self):
        code, out, ports = self.run_main(115200, argv=('/dev/fake', '--baud', '256000'))
        self.assertEqual(code, 1)
        self.assertEqual([p.baud for p in ports], [256000])


if __name__ == '__main__':
    unittest.main()
