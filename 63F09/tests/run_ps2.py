#!/usr/bin/env python3
"""run_ps2.py [-v] [--rtl] : PS/2 63F20 (keyboard and mouse channels).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  ps2.s     without devices (SET PS2 NOKEYBOARD, NOMOUSE) : registers after the reset, a byte sent to nobody (TXBUSY, then
            TXERR after 21.8 ms), the interrupt EIRQ10 on the mouse channel.  --rtl compares it with the RTL emulator
            (variable SOC63F09), which has no model of the devices.
  ps2dev.s  with the keyboard and the mouse of the simulator (simulator only) : reset ($FF : FA AA), identification (F2 :
            FA AB 83), LEDs, scan code set, echo, an unknown command (FE), a key typed by the script (SET PS2 KEYS=a at the
            label bk1), a key typed while the keyboard is inhibited (KEYS=b at bk2 : it waits until EN = 1), a mouse packet
            (SET PS2 MOUSE=5:-3:1 at bk3, after F4 : FA).
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100
WANT_PS2 = bytes.fromhex('00000003021090000100FF')
WANT_DEV = bytes.fromhex('FAAAFAAB83FAFAFAFA02EEFE1CF01C0032F032FA2905FDFF')


def build(tmp, name):
    s = os.path.join(HERE, 'ps2', name + '.s')
    o, e = os.path.join(tmp, name + '.o'), os.path.join(tmp, name + '.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


def symbols(elf):
    r = subprocess.run([os.path.join(BIN, 'm6809-unknown-elf-nm'), elf], capture_output=True, text=True)
    return {f[2]: int(f[0], 16) for f in (l.split() for l in r.stdout.splitlines()) if len(f) == 3}


def simh(tmp, name, body, n):
    out = os.path.join(tmp, name + '.bin')
    ini = os.path.join(tmp, name + '.ini')
    open(ini, 'w').write(body + 'dump %s %x-%x\nquit\n' % (out, RES, RES + n - 1))
    r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
    if verbose:
        print(r.stdout)
    return open(out, 'rb').read() if os.path.exists(out) else b''


bad = 0
tmp = tempfile.mkdtemp()

elf = build(tmp, 'ps2')
got = simh(tmp, 'ps2', 'set ps2 nokeyboard\nset ps2 nomouse\nload %s\nboot cpu\ngo\n' % elf, len(WANT_PS2))
ok = got == WANT_PS2
msg = '%-6s   %s' % ('ps2', 'OK' if ok else 'FAIL %s' % got.hex())
bad += 0 if ok else 1
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--elf', elf, '--ticks', '8000000000', '--peek', '0x%X:%d' % (RES, len(WANT_PS2))],
                       capture_output=True, text=True, timeout=3600)
    ref = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            ref += bytes(int(t, 16) for t in m.group(2).split())
    same = bytes(ref[:len(WANT_PS2)]) == got
    msg += ' ; RTL %s' % ('same' if same else 'DIFFERENT %s' % bytes(ref[:len(WANT_PS2)]).hex())
    bad += 0 if same else 1
print(msg)

elf = build(tmp, 'ps2dev')
s = symbols(elf)
body = ('load %s\nbreak %x\nbreak %x\nbreak %x\nboot cpu\nset ps2 keys=a\ngo\nset ps2 keys=b\ngo\nset ps2 mouse=5:-3:1\n'
        'nobreak all\ngo\n' % (elf, s['bk1'], s['bk2'], s['bk3']))
got = simh(tmp, 'ps2dev', body, len(WANT_DEV))
ok = got == WANT_DEV
print('%-6s   %s' % ('ps2dev', 'OK' if ok else 'FAIL %s' % got.hex()))
bad += 0 if ok else 1
sys.exit(1 if bad else 0)
