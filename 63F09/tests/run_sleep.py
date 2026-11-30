#!/usr/bin/env python3
"""run_sleep.py [-v] [--rtl] : SLEEP in the BAC (registers base+32..+43).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  sleep.s   values after the reset, the wake timer while awake, sleeps of mode 1, 2, 3 and SYNC with SLEEP_MODE 0, each of 24000
            periods of EXTAL ended by the wake timer: SYSCLK edges counted by the PTM during the sleep (about 24000 in modes 0 and 1,
            a few in modes 2 and 3: the peripherals are frozen), SLEEP_STATUS, SLEEP_MODE back to 0, WAKE_CAUSE.
  relock    the same program with SET BAC RELOCK=100 and =10000: the time of the run grows by the 9900 us of relock of the 3rd sleep.
  sleep2.s  WAKE_MASK in mode 2, driven by the script: a character sent to ACIA0 wakes the SoC and is lost ; then the wake timer
            (not in the mask) does not wake, EXT_EIRQ3 does.
  sync.s    SYNC after masked interrupts: a masked pulse of EIRQ14, then two masked lines (EIRQ14, EIRQ21) released before the next
            SYNC : each later SYNC waits for the timer (about 24000 SYSCLK edges).  Checks the correction of the core of the
            private tree (MASKEDI_REQ kept after the line was released).
--rtl runs sleep.s and sync.s on an RTL emulator with SLEEP (variable SOC63F09, default the private tree
~/cvs/gcc/work_63f09/sleep_vhdl_20261130/soc63f09.slp3) and compares the same bytes, the SYSCLK edges within 40 (the
synchronisations of the always-on domain).  sleep2.s on the RTL needs a peer on --pins and on the socket of ACIA0 : see
run_sleep2_rtl.py in that tree.
"""
import os, re, subprocess, sys, tempfile

EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/sleep_vhdl_20261130/soc63f09.slp3')

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100


def build(tmp, name):
    s = os.path.join(HERE, 'sleep', name + '.s')
    o, e = os.path.join(tmp, name + '.o'), os.path.join(tmp, name + '.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build of %s failed: %s' % (name, r.stderr))
    return e


def run(tmp, script, n):
    out = os.path.join(tmp, 'r.bin')
    if os.path.exists(out):
        os.remove(out)
    ini = os.path.join(tmp, 's.ini')
    open(ini, 'w').write(script + 'dump %s %x-%x\nquit\n' % (out, RES, RES + n - 1))
    r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
    if verbose:
        print(r.stdout)
    return (open(out, 'rb').read() if os.path.exists(out) else b''), r.stdout


def cycles(text):
    m = re.search(r'core 0 started .* cycles=(\d+)', text)
    return int(m.group(1)) if m else None


bad = 0
tmp = tempfile.mkdtemp()
elf = build(tmp, 'sleep')
got, _ = run(tmp, 'load %s\nboot cpu\ngo\n' % elf, 44)
want = [(0, 0, 0), (1, 0, 0), (2, 0xFF, 0), (3, 0x7F, 0), (4, 0, 0), (5, 0, 0)] + [(6 + i, 0, 0) for i in range(4)]
want += [(10, 0x40, 0)] + [(11 + i, 0, 0) for i in range(4)] + [(15, 0, 0)]
edges = {16: 24000, 22: 7, 28: 7, 34: 24000, 41: 48000}
for base, mode in ((16, 1), (22, 2), (28, 3), (34, 0)):
    want += [(base + 2, 0x80 | mode if mode else 0x03, 0), (base + 3, 0, 0), (base + 4, 0x40, 0), (base + 5, 0, 0)]
want += [(40, 2, 0), (43, 0xFF, 0)]
wrong = [k for k, v, t in want if len(got) <= k or abs(got[k] - v) > t]
for base, e in edges.items():
    if len(got) > base + 1:
        n = (got[base] << 8) | got[base + 1]
        if verbose:
            print('  edges during the sleep at +%d: %d' % (base, n))
        if abs(n - e) > 16:
            wrong.append(base)
print('sleep    %s' % ('OK' if not wrong and len(got) == 44 else 'FAIL at %s : %s' % (wrong, got.hex())))
bad += 1 if wrong or len(got) != 44 else 0
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--elf', elf, '--ticks', '1500000000', '--peek', '0x%X:44' % RES],
                       capture_output=True, text=True, timeout=3600)
    ref = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            ref += bytes(int(t, 16) for t in m.group(2).split())
    ref = bytes(ref[:44])
    diff = []
    for k in range(44):
        base = k if k in edges else (k - 1 if k - 1 in edges else None)
        if base is not None:
            continue
        if len(ref) <= k or len(got) <= k or ref[k] != got[k]:
            diff.append(k)
    for base in edges:
        if len(ref) > base + 1 and abs(((ref[base] << 8) | ref[base + 1]) - ((got[base] << 8) | got[base + 1])) > 40:
            diff.append(base)
    print('sleep    RTL %s%s' % ('same' if not diff else 'DIFFERENT at %s' % diff, '' if not verbose else ' ' + ref.hex()))
    bad += 1 if diff else 0

elf3 = build(tmp, 'sync')
got, _ = run(tmp, 'load %s\nboot cpu\ngo\n' % elf3, 6)
ok = len(got) == 6 and got[2] == 2 and got[5] == 0xFF and all(abs(((got[k] << 8) | got[k + 1]) - 24000) < 40 for k in (0, 3))
msg = 'sync     %s' % ('OK' if ok else 'FAIL %s' % got.hex())
bad += 0 if ok else 1
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--elf', elf3, '--ticks', '500000000', '--peek', '0x%X:6' % RES],
                       capture_output=True, text=True, timeout=3600)
    ref = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            ref += bytes(int(t, 16) for t in m.group(2).split())
    same = len(ref) >= 6 and ref[2] == got[2] and ref[5] == got[5] and \
        all(abs(((ref[k] << 8) | ref[k + 1]) - ((got[k] << 8) | got[k + 1])) <= 40 for k in (0, 3))
    msg += ' ; RTL %s' % ('same' if same else 'DIFFERENT %s' % bytes(ref[:6]).hex())
    bad += 0 if same else 1
print(msg)

t = []
for us in (100, 10000):
    _, out = run(tmp, 'set bac relock=%d\nload %s\nboot cpu\ngo\nshow cpu state\n' % (us, elf), 41)
    t.append(cycles(out))
ok = None not in t and abs((t[1] - t[0]) - 9900 * 100) < 2000
print('relock   %s (run %s cycles longer, want 990000)' % ('OK' if ok else 'FAIL', None if None in t else t[1] - t[0]))
bad += 0 if ok else 1

elf2 = build(tmp, 'sleep2')
script = ('load %s\nreset\nstep 1000000\nex bac sleepstate\nsend "x"\nstep 1000000\nex bac sleepstate\n'
          'set bac assert=EIRQ3\nstep 50000\nset bac release=EIRQ3\nstep 1000000\n' % elf2)
got, out = run(tmp, script, 8)
states = re.findall(r'SLEEPSTATE:\s+(\d+)', out)
ok = got == bytes.fromhex('00108200084082ff') and states == ['001', '001']
print('sleep2   %s' % ('OK' if ok else 'FAIL %s, asleep %s' % (got.hex(), states)))
bad += 0 if ok else 1
sys.exit(1 if bad else 0)
