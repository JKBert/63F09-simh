#!/usr/bin/env python3
"""run_nor.py [-v] [--rtl] : the NOR flash of the byte side (tests/nor/nor.c, compiled by the installed GCC).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

A window of the AMC on $F80000000 (16 MiB, byte side) ; CFI query, autoselect, back to read, byte program of 256 bytes with DQ6
polling, verify, a program only clears bits, sector erase, signature.  The program prints one line per check on ACIA0.  The NOR
is backed by a file (SET AMC NORFILE) : the signature ($63 $F0 at +$60000) must be in it after the run.  --rtl also runs it on the
RTL emulator (variable SOC63F09, --nor) and compares the verdict of each check (the counts of polls depend on the times).
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl')
verbose = '-v' in sys.argv


def verdicts(text):
    return [(m.group(1), m.group(2)) for m in re.finditer(r'^(\d) .*? (OK|FAIL) ', text, re.M)]


tmp = tempfile.mkdtemp()
elf, img = os.path.join(tmp, 'nor.elf'), os.path.join(tmp, 'nor.bin')
r = subprocess.run([os.path.join(BIN, 'm6809-unknown-elf-gcc'), '-m63f09', '-msoc', '-Os', os.path.join(HERE, 'nor', 'nor.c'),
                    '-o', elf], capture_output=True, text=True)
if r.returncode:
    sys.exit('build failed: %s' % r.stderr)
ini = os.path.join(tmp, 's.ini')
open(ini, 'w').write('set cpu extbase=F00000000\nset cpu extmem=16\nset amc nor=F80000000:1000000\nset amc norfile=%s\nload %s\nboot cpu\ngo\nquit\n' % (img, elf))
out = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=300, stdin=subprocess.DEVNULL).stdout
if verbose:
    print(out)
v = verdicts(out)
sig = open(img, 'rb').read()[0x60000:0x60002] if os.path.exists(img) else b''
ok = len(v) == 9 and all(x == 'OK' for _, x in v) and 'ALL OK' in out and sig == b'\x63\xf0'
print('simulator: %s (%d checks, file %s)' % ('OK' if ok else 'FAIL', len(v), sig.hex() or 'missing'))
bad = 0 if ok else 1
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--ext', '0xF00000000:0x1000000', '--nor', '0xF80000000:0x1000000,prog=20,erase=200',
                        '--acia', '0,baud=1500000,out=-', '--elf', elf, '--ticks', '3000000000'],
                       capture_output=True, text=True, timeout=3600)
    vr = verdicts(r.stdout)
    same = vr == v and 'ALL OK' in r.stdout
    print('RTL emulator: %s' % ('same verdicts (%d checks)' % len(vr) if same else 'DIFFERENT %s' % vr))
    bad += 0 if same else 1
sys.exit(1 if bad else 0)
