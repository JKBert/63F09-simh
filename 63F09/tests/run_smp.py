#!/usr/bin/env python3
"""run_smp.py [-v] [--rtl] : the BAC 63F81 and two cores (programs of tests/smp, assembled by the installed toolchain).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  lock.s    two cores add 1000 each to one counter between LOCK and UNLOCK : $07D0 (example of the manual).
  nolock    the same without LOCK / UNLOCK : the increments of one core are lost (RTL : $03E9, given by the manual) ; only printed,
            the value depends on the interleaving.
  regs.s    registers of the BAC from both cores (+1, +29, +30, +31, refused writes of +0, assignment mask), a core that cannot
            stop itself, core 0 stopped then restarted by core 1.
  reroute.s the core of an active line is chosen again when the masks change, no candidate: no core.
  is.s      MD(IS) : requests held after an interrupt until S is used, LDMD allowed again in a SWI3 handler.
  wdg.s     (tests/wdg) the watchdog resets the SoC: the RAM is kept, the BAC is reset (speed 3, config $01), ACT reads 1.
  irq.s     routing of EIRQ23 (ACIA0, transmitter empty) by the assignment masks $FF, $02, $01 : log of the cores that served.
--rtl also runs the programs on the RTL emulator (variable SOC63F09, two cores) and compares the same bytes.
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
SMP = os.path.join(HERE, 'smp')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/github/63F09-emulator/build/soc63f09')
verbose = '-v' in sys.argv
rtl = '--rtl' in sys.argv
RES = 0xFFFFC0100

# name, source, expected bytes {offset from RES: value}, RTL ticks
CASES = [
    ('lock', 'lock.s', {0x00: 0x07, 0x01: 0xD0, 0x10: 1, 0x11: 1}, 400000000),
    ('nolock', None, {0x10: 1, 0x11: 1}, 400000000),
    ('regs', 'regs.s', dict(list(zip(range(0, 11), [0x01, 0x28, 0x03, 0x64, 0x01, 0x01, 0x06, 0x32, 0x06, 0x5A, 0x03]))
                            + list(zip(range(0x40, 0x46), [0x02, 0x29, 0x03, 0x02, 0x01, 0x01]))), 30000000),
    ('irq', 'irq.s', dict([(0, 10), (1, 1), (2, 1), (3, 10)]
                          + list(zip(range(0x10, 0x1A), [1, 0, 1, 0, 1, 1, 1, 0, 0, 0]))), 30000000),
    ('reroute', 'reroute.s', {0x00: 2, 0x10: 0, 0x11: 1, 0x20: 0, 0x21: 1}, 300000000),
    ('is', 'is.s', {0: 0x31, 1: 0, 2: 1, 3: 0xAA}, 30000000),
    ('wdg', '../wdg/wdg.s', {0: 1, 1: 1, 2: 3, 3: 1, 4: 0xFF}, 60000000),
]
SIZE = 0x48


def build(tmp, name, src):
    text = open(os.path.join(SMP, src or 'lock.s')).read()
    if src is None:
        text = '\n'.join(l for l in text.splitlines() if l.strip() not in ('lock', 'unlock')) + '\n'
    s = os.path.join(tmp, name + '.s')
    open(s, 'w').write(text)
    o, e = os.path.join(tmp, name + '.o'), os.path.join(tmp, name + '.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build of %s failed: %s' % (name, r.stderr))
    return e


def run_sim(tmp, elf):
    out = os.path.join(tmp, 'sim.bin')
    ini = os.path.join(tmp, 's.ini')
    # the RTL emulator is built with a shared FPU by default
    open(ini, 'w').write('set bac fpu=shared\nload %s\nboot cpu\ngo\ndump %s %x-%x\nquit\n' % (elf, out, RES, RES + SIZE - 1))
    r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
    if verbose:
        print(r.stdout)
    return open(out, 'rb').read() if os.path.exists(out) else b''


def run_rtl(elf, ticks):
    r = subprocess.run([EMU, '--ncpus', '2', '--elf', elf, '--ticks', str(ticks), '--peek', '0x%X:%d' % (RES, SIZE)],
                       capture_output=True, text=True, timeout=3600)
    got = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            got += bytes(int(t, 16) for t in m.group(2).split())
    return bytes(got[:SIZE])


bad = 0
tmp = tempfile.mkdtemp()
for name, src, want, ticks in CASES:
    elf = build(tmp, name, src)
    got = run_sim(tmp, elf)
    wrong = [k for k, v in want.items() if len(got) <= k or got[k] != v]
    msg = 'OK  ' if not wrong and len(got) == SIZE else 'FAIL at %s' % ['+%02X' % k for k in wrong]
    if name == 'nolock' and len(got) == SIZE:
        msg += ' counter $%02X%02X' % (got[0], got[1])
    if rtl:
        ref = run_rtl(elf, ticks)
        keys = sorted(want) if name != 'nolock' else [0x10, 0x11]
        if name == 'is':
            keys = [0, 1, 2]        # an illegal instruction ends the RTL simulation (finish): +3 is not reached there
        same = len(ref) == SIZE and all(ref[k] == got[k] for k in keys)
        msg += ' ; RTL %s' % ('same' if same else 'DIFFERENT %s' % ref[:0x20].hex())
        if name == 'nolock' and len(ref) == SIZE:
            msg += ' (RTL counter $%02X%02X)' % (ref[0], ref[1])
        bad += 0 if same else 1
    bad += 0 if msg.startswith('OK') else 1
    print('%-8s %s' % (name, msg))
sys.exit(1 if bad else 0)
