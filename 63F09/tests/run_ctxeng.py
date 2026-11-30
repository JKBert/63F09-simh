#!/usr/bin/env python3
"""run_ctxeng.py [-v] [--rtl] : the context engine of the MMU and the context store of the BAC (tests/ctx/ctx.s).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

Compact register map (no windows), CTX_STATUS of CLEAR, SAVE, SWAP, LOAD of an absent task, reserved code, DROP, a store filled up
to FULL (256 slots), the background search, SPILL and FILL through the context window of the DMA (image of 512 bytes at $F:0000:1000),
FILL of a resident task, SPILL to a zone that is not aligned.  Expected values below (read on the RTL emulator built from the SoC tree,
soc63f09.win9) ; --rtl runs the RTL emulator too (variable SOC63F09) and compares the status bytes and the whole image.
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/amc_win_20261129/soc63f09.win9')
verbose = '-v' in sys.argv
RES, IMG = 0xFFFFC0100, 0xF00001000

WANT = bytes.fromhex('40FFFF10124001 0A400101 0A4001 0A 12 82 08 12 22 FF 32 12 01 02 10 02 0A 12 22 02 FF'.replace(' ', ''))
IMG_HEAD = bytes.fromhex('0100012300012020' '0700045600034010' '0F000789ABCDE000')


def build(tmp):
    s = os.path.join(HERE, 'ctx', 'ctx.s')
    o, e = os.path.join(tmp, 'ctx.o'), os.path.join(tmp, 'ctx.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


def peek(elf, addr, n):
    r = subprocess.run([EMU, '--ncpus', '2', '--elf', elf, '--ticks', '200000000', '--peek', '0x%X:%d' % (addr, n)],
                       capture_output=True, text=True, timeout=3600)
    got = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            got += bytes(int(t, 16) for t in m.group(2).split())
    return bytes(got[:n])


tmp = tempfile.mkdtemp()
elf = build(tmp)
o1, o2 = os.path.join(tmp, 'res.bin'), os.path.join(tmp, 'img.bin')
ini = os.path.join(tmp, 's.ini')
open(ini, 'w').write('set cpu extbase=F00000000\nset cpu extmem=16\nset mmu nolegacy\nload %s\nboot cpu\ngo\ndump %s %x-%x\ndump %s %x-%x\nquit\n'
                     % (elf, o1, RES, RES + len(WANT) - 1, o2, IMG, IMG + 511))
subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
res = open(o1, 'rb').read() if os.path.exists(o1) else b''
img = open(o2, 'rb').read() if os.path.exists(o2) else b''
bad = 0
for k, v in enumerate(WANT):
    if len(res) <= k or res[k] != v:
        print('  status byte %2d : got %s want %02X' % (k, '%02X' % res[k] if len(res) > k else None, v))
        bad += 1
if img[:len(IMG_HEAD)] != IMG_HEAD:
    print('  image of the SPILL : %s' % img[:24].hex())
    bad += 1
print('simulator: %s (%d status bytes, image of %d bytes)' % ('OK' if not bad else '%d FAILURES' % bad, len(WANT), len(img)))
if '--rtl' in sys.argv:
    r1, r2 = peek(elf, RES, len(WANT)), peek(elf, IMG, 512)
    same = r1 == res and r2 == img
    if not same:
        bad += 1
        print('  RTL status %s\n  sim status %s' % (r1.hex(), res.hex()))
        diff = [i for i in range(512) if i >= len(r2) or i >= len(img) or r2[i] != img[i]]
        print('  image: %d bytes differ, first at +%s' % (len(diff), hex(diff[0]) if diff else '-'))
    print('RTL emulator: %s' % ('same status bytes and same image of 512 bytes' if same else 'DIFFERENT'))
sys.exit(1 if bad else 0)
