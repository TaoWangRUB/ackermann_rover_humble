#!/usr/bin/env python3
"""Ask an RPLidar which model it is and at which baud rate it answers, before
its driver is set up (ROVER_LIDAR_BAUD for rover-lidar.service).

    python3 scripts/rover_units/rplidar_info.py [PORT] [--baud B ...]

PORT defaults to /dev/rover-lidar. Each baud rate (default 115200, 256000,
460800) gets STOP, GET_INFO and GET_HEALTH, nothing else: no scan and no
motor command. DTR is asserted while the port is open, which on the USB
adapter of an A1 or A2 holds the motor off (Slamtec's SDK clears DTR to start
it); once the port is closed the adapter may let the motor spin. Prints one line
per rate and, when the lidar answered, the setting to use. Exit 0: it
answered; 1: no answer at any rate; 2: the port cannot be used (missing,
held by another process such as the driver: stop rover-lidar first).

Reads nothing but the lidar's answers. Python 3.6 or later and pyserial
(the rover computers have python3-serial on the host).
"""
import argparse
import os
import struct
import sys
import time

DEFAULT_PORT = '/dev/rover-lidar'
DEFAULT_BAUDS = (115200, 256000, 460800)

SYNC = 0xA5
STOP = 0x25
GET_INFO = 0x50
GET_HEALTH = 0x52
# Answer descriptor: A5 5A, 30-bit length and 2-bit mode (little endian), type.
DESCRIPTOR_LEN = 7
INFO_TYPE, INFO_LEN = 0x04, 20
HEALTH_TYPE, HEALTH_LEN = 0x06, 3
HEALTH_STATES = {0: 'good', 1: 'warning', 2: 'error'}


def request(command):
    return bytes([SYNC, command])


def parse_descriptor(data):
    """(length, mode, type) of an answer descriptor, or None if it is not one."""
    if len(data) != DESCRIPTOR_LEN or data[0] != 0xA5 or data[1] != 0x5A:
        return None
    word, = struct.unpack('<I', bytes(data[2:6]))
    return word & 0x3FFFFFFF, word >> 30, data[6]


def model_name(model):
    """The model name as Slamtec's SDK makes it from the model byte
    (sl_lidar_driver.cpp, GetModelNameStringByModelID)."""
    major, sub = model >> 4, model & 0x0F
    for first, letter in ((12, 'M'), (9, 'T'), (6, 'S'), (4, 'C')):
        if major >= first:
            return '%s%dM%d' % (letter, major - first + 1, sub)
    return 'A%dM%d' % (major, sub)


def parse_info(payload):
    payload = bytes(payload)
    model, fw_minor, fw_major, hardware = payload[0], payload[1], payload[2], payload[3]
    return {'model': model, 'name': model_name(model),
            'firmware': '%d.%02d' % (fw_major, fw_minor), 'hardware': hardware,
            'serial': ''.join('%02X' % b for b in payload[4:20])}


def parse_health(payload):
    payload = bytes(payload)
    status, = struct.unpack('<B', payload[:1])
    error, = struct.unpack('<H', payload[1:3])
    return {'status': HEALTH_STATES.get(status, 'unknown(%d)' % status), 'error': error}


def ask(port, command, kind, length):
    """Send a request and read its answer; the payload, or None."""
    port.reset_input_buffer()
    port.write(request(command))
    descriptor = parse_descriptor(port.read(DESCRIPTOR_LEN))
    if descriptor is None or descriptor[0] != length or descriptor[2] != kind:
        return None
    payload = port.read(length)
    return payload if len(payload) == length else None


def probe(port):
    """STOP, GET_INFO, GET_HEALTH on an open port: a dict, or None without an answer."""
    port.write(request(STOP))
    time.sleep(0.05)   # the lidar needs 1 ms after STOP; leftover bytes are dropped next
    info = ask(port, GET_INFO, INFO_TYPE, INFO_LEN)
    if info is None:
        return None
    result = parse_info(info)
    health = ask(port, GET_HEALTH, HEALTH_TYPE, HEALTH_LEN)
    result['health'] = parse_health(health) if health is not None else None
    return result


def holders(path):
    """PIDs whose open files include the tty behind path (as far as /proc shows)."""
    target = os.path.realpath(path)
    found = []
    for pid in os.listdir('/proc'):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        fd_dir = os.path.join('/proc', pid, 'fd')
        try:
            names = os.listdir(fd_dir)
        except OSError:
            continue
        for fd in names:
            try:
                if os.readlink(os.path.join(fd_dir, fd)) == target:
                    found.append(int(pid))
                    break
            except OSError:
                continue
    return found


def describe(baud, result):
    if result is None:
        return 'baud=%d no answer' % baud
    health = result['health']
    return ('baud=%d model=%s (0x%02x) firmware=%s hardware=%d serial=%s health=%s'
            % (baud, result['name'], result['model'], result['firmware'], result['hardware'],
               result['serial'],
               '%s(error %d)' % (health['status'], health['error']) if health else 'no answer'))


def main(argv=None, open_port=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('port', nargs='?', default=DEFAULT_PORT)
    parser.add_argument('--baud', type=int, action='append',
                        help='baud rate to try (repeatable; default %s)'
                        % ', '.join(str(b) for b in DEFAULT_BAUDS))
    args = parser.parse_args(argv)
    bauds = args.baud or list(DEFAULT_BAUDS)

    if open_port is None:
        if not os.path.exists(args.port):
            print('%s does not exist' % args.port, file=sys.stderr)
            return 2
        held = holders(args.port)
        if held:
            print('%s is open in pid %s: stop rover-lidar (or whatever holds it) first'
                  % (args.port, ' '.join(str(p) for p in held)), file=sys.stderr)
            return 2
        import serial   # here, so the parsing above is testable without pyserial

        def open_port(baud):
            port = serial.Serial()
            port.port = args.port
            port.baudrate = baud
            port.timeout = 1.0
            port.dtr = True    # A1/A2 adapters: motor off while open with DTR asserted
            port.open()
            return port

    answered = None
    for baud in bauds:
        try:
            port = open_port(baud)
        except Exception as exc:   # pyserial raises SerialException or OSError
            print('cannot open %s at %d: %s' % (args.port, baud, exc), file=sys.stderr)
            return 2
        try:
            result = probe(port)
        finally:
            port.close()
        print(describe(baud, result))
        if result is not None and answered is None:
            answered = (baud, result)
            break
    if answered is None:
        print('no answer at %s baud: is the lidar powered, and is this its port?'
              % ', '.join(str(b) for b in bauds))
        return 1
    print('ROVER_LIDAR_BAUD=%d   (%s answered at that rate)' % (answered[0], answered[1]['name']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
