#!/usr/bin/env python3
"""run_comp_iommu.py [-v] : the IOMMU 63F68 (slot 10 of the companion), with the parity engine as the DMA master (client 5) :
everything closed after a reset, the rights to read and to write, the bounds by pages, the bounds of an open window which do not
change, the window of another client, the note of the first refusal, its count and its interrupt (bit 9 of the sources).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude
"""
import os, subprocess, sys, types

HERE = os.path.dirname(os.path.abspath(__file__))
argv, sys.argv = sys.argv, [sys.argv[0]]
M = types.ModuleType('run_mmu')         # the helpers of run_mmu.py, without its cases
M.__file__ = os.path.join(HERE, 'run_mmu.py')
exec(open(M.__file__).read().split('\nbad = 0\n')[0], M.__dict__)
sys.argv = argv
AM, W, R = M.AM, M.W, M.R

PAGES = 8
N, LINES = 4, 2
SIZE = 64 * LINES
CLIENT = 5                                          # the parity engine
SRC = [0x1000 + 0x400 * i for i in range(N)]        # all in the page 1
DATA = [bytes((i * 59 + k * 7 + (k >> 3)) & 255 for k in range(SIZE)) for i in range(N)]
READ, WRITE, OPEN = 1 << 29, 1 << 30, 1 << 31
FILL = b'\xa5' * SIZE
# where each case writes P and Q
CASES = {'reset': (0x2000, 0x2800), 'no window to write': (0x3000, 0x3800), 'open': (0x4000, 0x4800),
         'bounds': (0x4FC0, 0x4400), 'no right to read': (0x4200, 0x4A00), 'another client': (0x6000, 0x6800)}


def mul(a, b):
    r = 0
    while a:
        if a & 1:
            r ^= b
        a >>= 1
        b = (b << 1) ^ (0x11D if b & 0x80 else 0)
    return r


def combine(coefs, blocks):
    out = bytearray(SIZE)
    for c, blk in zip(coefs, blocks):
        for k in range(SIZE):
            out[k] ^= mul(c, blk[k])
    return bytes(out)


def store(base, offset, v):
    """a 32-bit register, little endian"""
    return '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>%s+%d\n' % (v.to_bytes(4, 'little').hex().upper(), base, offset)


def reg(r, v):
    return store('PQ', 8 * r, v)


def window(client, w, first, last, flags):
    """the two words of a window : first page, then last page and the flags"""
    n = 32 + 4 * (client - 1) + w
    return store('IOM', 8 * n, first) + store('IOM', 8 * n + 4, last | flags)


def program():
    body = M.PRELUDE
    for k in range(1, 6):
        body += M.mapping(0, 0xFFFF0000 + k * 0x1000, 0xFFFFF0 + k, AM | M.X | R)
    body += M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)
    body += M.mapping(0, 0xFFFC1000, 0xE00048, AM | W | R)      # slot 9
    body += M.mapping(0, 0xFFFC2000, 0xE00078, AM | W | R)      # slot 15
    body += M.mapping(0, 0xFFFC3000, 0xE00050, AM | W | R)      # slot 10
    for p in range(PAGES):
        body += M.mapping(0, 0xFFF00000 + p * 0x1000, p, AM | W | R)
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'
    # the processor writes the memory of the companion without the IOMMU : the sources, then A5 where the engine will write
    fill = [(a, data) for a, data in zip(SRC, DATA)] + [(a, FILL) for pair in CASES.values() for a in pair]
    for a, data in fill:
        for i in range(0, len(data), 4):
            body += '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>$%08X\n' % (data[i:i + 4].hex().upper(), 0xFFF00000 + a + i)
    res = []
    lab = [0]

    def keep(name, addr):
        res.append(name)
        return '\t\tLDQ\t\t>%s\n\t\tSTQ\t\t>RES+%d\n' % (addr, 4 * (len(res) - 1))

    def run(name):
        """P and Q of the four sources, then what the IOMMU has noted, cleared"""
        lab[0] += 1
        dp, dq = CASES[name]
        t = reg(4, N) + ''.join(reg(16 + i, a // 64) + reg(32 + i, 1 | (1 << i) << 8) for i, a in enumerate(SRC))
        t += reg(5, LINES) + reg(6, dp // 64) + reg(7, dq // 64) + reg(1, 0x31)
        t += 'W%d\t\tLDA\t\t>PQ+16\n\t\tBITA\t#$02\n\t\tBEQ\t\tW%d\n' % (lab[0], lab[0])
        t += reg(2, 2)                                          # the interrupt of the engine
        t += keep(name + ' : flag', 'IOM+16') + keep(name + ' : first refusal', 'IOM+24') + keep(name + ' : count', 'IOM+32')
        t += keep(name + ' : sources', 'MAP+48')
        t += store('IOM', 16, 1) + keep(name + ' : flag cleared', 'IOM+16') + keep(name + ' : sources cleared', 'MAP+48')
        return t

    pages = '\t\t'
    body += keep('ID', 'IOM+0') + keep('clients and windows', 'IOM+8') + keep('a window at reset', 'IOM+%d' % (8 * 48 + 4))
    body += run('reset')
    # the sources to be read, nothing to be written
    body += window(CLIENT, 0, 1, 1, OPEN | READ)
    body += run('no window to write')
    # the page 4 to be written
    body += window(CLIENT, 1, 4, 4, OPEN | WRITE)
    body += run('open')
    body += run('bounds')                                       # P ends in the page 5
    # an open window : its bounds do not change ; then closed
    body += window(CLIENT, 0, 2, 7, OPEN | READ | WRITE)
    body += keep('first page of an open window', 'IOM+%d' % (8 * 48)) + keep('last page of an open window', 'IOM+%d' % (8 * 48 + 4))
    body += store('IOM', 8 * 48 + 4, 0) + keep('closed', 'IOM+%d' % (8 * 48 + 4))
    # the sources in a window which only lets write : they read as zeros
    body += window(CLIENT, 0, 1, 1, OPEN | WRITE)
    body += run('no right to read')
    # every window of the engine closed, one of another client open on everything
    body += store('IOM', 8 * 48 + 4, 0) + store('IOM', 8 * 49 + 4, 0)
    body += window(CLIENT + 1, 0, 0, PAGES - 1, OPEN | READ | WRITE)
    body += run('another client')
    body += 'END\t\tBRA\t\tEND\n'
    equ = 'LCTRL\tEQU\t$FFFE1021\nPQ\t\tEQU\t$FFFC1000\nMAP\t\tEQU\t$FFFC2000\nIOM\t\tEQU\t$FFFC3000\n'
    return body + M.EQUS + equ + M.VECT, res


asm, names = program()
tmp, elf = M.build(asm)
if tmp is None:
    sys.exit(elf)
res, dump = (os.path.join(tmp, n) for n in ('res.bin', 'mem.bin'))
open(os.path.join(tmp, 's.ini'), 'w').write(
    'set cpu extbase=F00000000\nset cpu extmem=1\nset comp enable\nset comp mem=1\nload %s\nreset\ngo\ndump %s %X-%X\n'
    'dump %s 0-%X\nquit\n' % (elf, res, M.RESULT, M.RESULT + 4 * len(names) - 1, dump, PAGES * 0x1000 - 1))
r = subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=300)
if '-v' in sys.argv:
    print(r.stdout, r.stderr, tmp)
bad = checks = 0


def check(label, got, want):
    global bad, checks
    checks += 1
    if got != want:
        bad += 1
        fmt = lambda x: x[:8].hex() if isinstance(x, bytes) else '%08X' % x if isinstance(x, int) else x
        print('FAIL %s : %s, expected %s' % (label, fmt(got), fmt(want)))
    elif '-v' in sys.argv:
        print('ok   %s' % label)


m = open(dump, 'rb').read()
res = open(res, 'rb').read()
v = {n: int.from_bytes(res[4 * i:4 * i + 4], 'little') for i, n in enumerate(names)}


def refusal(write, page):
    return write << 31 | CLIENT << 24 | page


check('ID', v['ID'], 0x63F68001)
check('clients and windows', v['clients and windows'], 4 << 8 | 8)
check('closed after a reset', v['a window at reset'], 0)
# name : (first refusal or None, lines refused)
for name, (first, count) in {'reset': (refusal(0, 1), N * LINES + 2 * LINES), 'no window to write': (refusal(1, 3), 2 * LINES),
                             'open': (None, 0), 'bounds': (refusal(1, 5), 1), 'no right to read': (refusal(0, 1), N * LINES),
                             'another client': (refusal(0, 1), N * LINES + 2 * LINES)}.items():
    check(name + ' : flag', v[name + ' : flag'], 0 if first is None else 1)
    if first is not None:
        check(name + ' : first refusal', v[name + ' : first refusal'], first)
    check(name + ' : count of lines', v[name + ' : count'], count)
    check(name + ' : interrupt, bit 9', v[name + ' : sources'] & 0x200, 0 if first is None else 0x200)
    check(name + ' : flag cleared', (v[name + ' : flag cleared'], v[name + ' : sources cleared'] & 0x200), (0, 0))
check('open window : the first page stays', v['first page of an open window'], 1)
check('open window : the last page and the rights stay', v['last page of an open window'], 1 | OPEN | READ)
check('a window closes', v['closed'] & OPEN, 0)
P, Q = combine([1] * N, DATA), combine([1 << i for i in range(N)], DATA)
ZERO = bytes(SIZE)
for name, p, q in (('reset', FILL, FILL), ('no window to write', FILL, FILL), ('open', P, Q), ('bounds', P[:64] + FILL[64:], Q),
                   ('no right to read', ZERO, ZERO), ('another client', FILL, FILL)):
    dp, dq = CASES[name]
    check(name + ' : P in memory', m[dp:dp + SIZE], p)
    check(name + ' : Q in memory', m[dq:dq + SIZE], q)
print('%d checks, %d failed' % (checks, bad))
sys.exit(1 if bad else 0)
