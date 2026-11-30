#!/usr/bin/env python3
"""run_spi.py [-v] [--rtl] : SPI 63F52 (master), its MRAM and its RTC.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  spi.s    the engine with the test slave on SS0 (SET SPI ECHO=0 / soc63f09 --spi-slave : answers the previous byte, $A5 first) :
           reset values, access to the divisor, transfers, the transmit register (a waiting byte is replaced), a byte received
           while DR is set, interrupt EIRQ13.  --rtl compares with the RTL emulator (variable SOC63F09).  Byte 5, the LSB of
           the divisor read back, was the status register on the RTL until 63F52.vhd was corrected (2026-11-30 : its read
           cleared DIV at the fall of E, the edge at which the value is taken).
  devs.s   MRAM MR25H256A on SS1 and RTC RX4111CE on SS2 (simulator only : soc63f09 has no model of them).
  lost     the same RTC after SET SPI RTCLOST : VLF = 1, 2000-01-01.
  host.s   the RTC by default : the local time of the host, then a time written by the program read back (kept as an offset).
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100
KNOWN = set()


def build(tmp, name):
    s = os.path.join(HERE, 'spi', name + '.s')
    o, e = os.path.join(tmp, name + '.o'), os.path.join(tmp, name + '.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


def sim(tmp, pre, elf, n):
    out = os.path.join(tmp, 'r.bin')
    if os.path.exists(out):
        os.remove(out)
    ini = os.path.join(tmp, 's.ini')
    open(ini, 'w').write('%sload %s\nboot cpu\ngo\ndump %s %x-%x\nquit\n' % (pre, elf, out, RES, RES + n - 1))
    r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=300, stdin=subprocess.DEVNULL)
    if verbose:
        print(r.stdout)
    return open(out, 'rb').read() if os.path.exists(out) else b''


bad = 0
tmp = tempfile.mkdtemp()
WANT = bytes.fromhex('40FFFF40012340A511002233' '55778077' '000188FFFFFF')
elf = build(tmp, 'spi')
got = sim(tmp, 'set spi echo=0\n', elf, len(WANT))
ok = got == WANT
print('spi      %s' % ('OK' if ok else 'FAIL %s' % got.hex()))
bad += 0 if ok else 1
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--spi-slave', '--elf', elf, '--ticks', '1500000000', '--peek', '0x%X:%d' % (RES, len(WANT))],
                       capture_output=True, text=True, timeout=3600)
    ref = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            ref += bytes(int(t, 16) for t in m.group(2).split())
    diff = [k for k in range(len(WANT)) if k >= len(ref) or ref[k] != got[k]]
    same = set(diff) <= KNOWN
    print('spi      RTL %s%s' % ('same' if same else 'DIFFERENT at %s' % diff,
                                 ' (known difference at %s : RTL %s)' % (sorted(KNOWN), ref[5:6].hex()) if diff else ''))
    bad += 0 if same else 1

elf = build(tmp, 'devs')
WANT = bytes.fromhex('000002A1A2A3020EA35500FFFF55' '58592302301126' '00' '00000004011226' '11223344' '30FF')
got = sim(tmp, 'set spi rtctime=261130235958\n', elf, len(WANT))
ok = got == WANT
print('devs     %s' % ('OK (MRAM, RTC across midnight, RAM, STOP)' if ok else 'FAIL %s' % got.hex()))
bad += 0 if ok else 1
got = sim(tmp, 'set spi rtclost\n', elf, len(WANT))
want = bytes.fromhex('00000040010100' '02')
ok = got[14:22] == want
print('lost     %s' % ('OK (VLF = 1, 2000-01-01 Saturday)' if ok else 'FAIL %s' % got[14:22].hex()))
bad += 0 if ok else 1
import datetime


def bcd(v):
    return ((v // 10) << 4) | (v % 10)


def tbytes(t):
    return bytes([bcd(t.second), bcd(t.minute), bcd(t.hour), 1 << ((t.weekday() + 1) % 7), bcd(t.day), bcd(t.month),
                  bcd(t.year % 100)])


elf = build(tmp, 'host')
before = datetime.datetime.now()
got = sim(tmp, '', elf, 15)
after = datetime.datetime.now()
cands = [tbytes(before + datetime.timedelta(seconds=k)) for k in range(int((after - before).total_seconds()) + 2)]
ok = len(got) == 15 and got[0:7] in cands and got[8:14] == bytes.fromhex('040320020126') and got[7] in (5, 6) and got[14] == 0xFF
print('host     %s' % ('OK (the time of the day, then a time written and read back)' if ok else 'FAIL %s' % got.hex()))
bad += 0 if ok else 1
sys.exit(1 if bad else 0)
