#!/usr/bin/env python3
"""run_ptm.py [-v] [--rtl] : the PTM 63F40 (tests/ptm/ptm.s, assembled by the installed toolchain).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

The program only measures what does not depend on the speed of the core: the transfer register (timers held), the number of timeouts of
one timer while another one counts a fixed number of SYSCLK edges, the flags of a single shot, the flag after a write of a latch, the
dual 8-bit mode, the prescaler of timer 3, the interrupt EIRQ21.  Counts are allowed to differ by 1 (the phase of the two timers).
--rtl also runs it on the RTL emulator (variable SOC63F09) and compares with the same tolerance.
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/github/63F09-emulator/build/soc63f09')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100
SIZE = 16

# offset: (name, expected, tolerance)
WANT = {
    0: ('latch MSB written by STD (held)', 0x12, 0), 1: ('latch LSB written by STD', 0x34, 0),
    2: ('LSB written alone: MSB from the buffer', 0x12, 0), 3: ('LSB written alone', 0x56, 0),
    4: ('MSB written alone: no change', 0x12, 0), 5: ('MSB written alone: no change (LSB)', 0x56, 0),
    6: ('LSB read alone: copy of the last MSB read', 0x56, 0),
    7: ('timeouts of 100 edges in 5000 edges', 50, 1),
    8: ('single shot: flag cleared by status + LSB', 0, 0), 9: ('single shot: no second flag', 0, 0),
    10: ('flag after a write of the latch (odd timeouts)', 0, 0), 11: ('flag after a write of the latch (even)', 0, 0),
    12: ('two 8-bit counters, 50 edges, in 5000 edges', 100, 1), 13: ('timer 3 prescaled, 200 edges, in 5000', 25, 1),
    14: ('interrupts EIRQ21 every 100 edges in 5000', 50, 1), 15: ('end mark', 0xFF, 0),
}


def build(tmp):
    s = os.path.join(HERE, 'ptm', 'ptm.s')
    o, e = os.path.join(tmp, 'ptm.o'), os.path.join(tmp, 'ptm.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


def check(got, who):
    bad = 0
    for k, (name, v, tol) in sorted(WANT.items()):
        ok = len(got) > k and abs(got[k] - v) <= tol
        bad += 0 if ok else 1
        if verbose or not ok:
            print('  %-4s %-52s %s %s (want %d)' % (who, name, 'OK  ' if ok else 'FAIL', got[k] if len(got) > k else None, v))
    return bad


tmp = tempfile.mkdtemp()
elf = build(tmp)
out = os.path.join(tmp, 'sim.bin')
ini = os.path.join(tmp, 's.ini')
open(ini, 'w').write('load %s\nboot cpu\ngo\ndump %s %x-%x\nquit\n' % (elf, out, RES, RES + SIZE - 1))
subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
got = open(out, 'rb').read() if os.path.exists(out) else b''
bad = check(got, 'sim')
print('simulator: %d of %d values wrong' % (bad, len(WANT)))
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--elf', elf, '--ticks', '300000000', '--peek', '0x%X:%d' % (RES, SIZE)],
                       capture_output=True, text=True, timeout=3600)
    ref = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            ref += bytes(int(t, 16) for t in m.group(2).split())
    b2 = check(bytes(ref[:SIZE]), 'rtl')
    print('RTL emulator: %d of %d values wrong' % (b2, len(WANT)))
    bad += b2
sys.exit(1 if bad else 0)
