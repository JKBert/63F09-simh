#!/usr/bin/env python3
"""run_twi.py [-v] [--rtl] : TWI 63F54 (I2C master) with the I2C EEPROM model (the one of soc63f09 --twi-eeprom).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  twi.s     EEPROM at $50 : reset values, write of two bytes, random read (repeated START), sequential read (MACK), an address
            that nobody acknowledges (AERR, STOP sent by the controller), a read by the interrupt EIRQ12 ; the EEPROM file holds
            the two bytes after the run.
  twi10.s   10-bit address $2A5 (TEN), EEPROM at $7A (it acknowledges the header) : write and read back.
--rtl compares both with the RTL emulator (variable SOC63F09).
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100
CASES = [('twi', '50', bytes.fromhex('4001F000' '4807' '01' '3C48' '3C075B' '4401' '013C' 'FF'), 1000000000),
         ('twi10', '7A', bytes.fromhex('F2493C01FF'), 300000000)]


def build(tmp, name):
    s = os.path.join(HERE, 'twi', name + '.s')
    o, e = os.path.join(tmp, name + '.o'), os.path.join(tmp, name + '.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


bad = 0
tmp = tempfile.mkdtemp()
for name, dev, want, ticks in CASES:
    elf = build(tmp, name)
    out, img = os.path.join(tmp, name + '.bin'), os.path.join(tmp, name + '.eep')
    ini = os.path.join(tmp, 's.ini')
    open(ini, 'w').write('set twi eeprom=%s\nset twi eepromfile=%s\nload %s\nboot cpu\ngo\ndump %s %x-%x\nquit\n'
                         % (dev, img, elf, out, RES, RES + len(want) - 1))
    r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=300, stdin=subprocess.DEVNULL)
    if verbose:
        print(r.stdout)
    got = open(out, 'rb').read() if os.path.exists(out) else b''
    ok = got == want
    if name == 'twi':
        f = open(img, 'rb').read() if os.path.exists(img) else b''
        ok = ok and f[0x10:0x12] == b'\x3c\x5b'
    msg = '%-6s   %s' % (name, 'OK' if ok else 'FAIL %s' % got.hex())
    bad += 0 if ok else 1
    if '--rtl' in sys.argv:
        r = subprocess.run([EMU, '--ncpus', '2', '--twi-eeprom', '0x' + dev, '--elf', elf, '--ticks', str(ticks),
                            '--peek', '0x%X:%d' % (RES, len(want))], capture_output=True, text=True, timeout=3600)
        ref = bytearray()
        for line in (r.stdout + r.stderr).splitlines():
            m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
            if m:
                ref += bytes(int(t, 16) for t in m.group(2).split())
        same = bytes(ref[:len(want)]) == got
        msg += ' ; RTL %s' % ('same' if same else 'DIFFERENT %s' % bytes(ref[:len(want)]).hex())
        bad += 0 if same else 1
    print(msg)
sys.exit(1 if bad else 0)
