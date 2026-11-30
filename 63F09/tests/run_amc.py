#!/usr/bin/env python3
"""run_amc.py [-v] [--rtl] : the control page of the AMC 63F42 (tests/amc/amc.s, assembled by the installed toolchain).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

Registers after the reset, shadow copies of BASE and MASK made effective by ATTR, reserved bit 6 of ATTR, page repeated every
64 bytes, one address seen on the byte side (SET AMC EXT8 / --ext8) then on the 64-bit side, priority of the lowest window, the
byte side without memory ($FF), LINK_CTRL (LINK_EN stays 0).  --rtl also runs it on the RTL emulator (variable SOC63F09).
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100
WANT = bytes.fromhex('0000000000F001F080800' '05A5AA5FF02FF')


def build(tmp):
    s = os.path.join(HERE, 'amc', 'amc.s')
    o, e = os.path.join(tmp, 'amc.o'), os.path.join(tmp, 'amc.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


tmp = tempfile.mkdtemp()
elf = build(tmp)
out = os.path.join(tmp, 'sim.bin')
ini = os.path.join(tmp, 's.ini')
open(ini, 'w').write('set cpu extbase=F00000000\nset cpu extmem=16\nset amc ext8=F00100000:10000\nload %s\nboot cpu\ngo\ndump %s %x-%x\nquit\n'
                     % (elf, out, RES, RES + len(WANT) - 1))
subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
got = open(out, 'rb').read() if os.path.exists(out) else b''
bad = 0 if got == WANT else 1
print('simulator: %s' % ('OK (%d bytes)' % len(WANT) if not bad else 'FAIL %s' % got.hex()))
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--ext', '0xF00000000:0x1000000', '--ext8', '0xF00100000:0x10000', '--elf', elf,
                        '--ticks', '20000000', '--peek', '0x%X:%d' % (RES, len(WANT))], capture_output=True, text=True, timeout=3600)
    ref = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            ref += bytes(int(t, 16) for t in m.group(2).split())
    same = bytes(ref[:len(WANT)]) == WANT
    print('RTL emulator: %s' % ('same %d bytes' % len(WANT) if same else 'DIFFERENT %s' % bytes(ref[:len(WANT)]).hex()))
    bad += 0 if same else 1
sys.exit(1 if bad else 0)
