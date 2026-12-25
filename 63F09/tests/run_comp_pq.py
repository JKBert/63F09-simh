#!/usr/bin/env python3
"""run_comp_pq.py [-v] : the parity engine 63F67 (slot 9 of the companion) : P and Q of four buffers, the interrupt (bit 8 of the word
of the sources), a check without writing, a lost block rebuilt, a refused command, an abort.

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
SRC = [0x1000 + 0x400 * i for i in range(N)]
DP, DQ, DR, DC = 0x4000, 0x5000, 0x6000, 0x6800
DATA = [bytes((i * 59 + k * 7 + (k >> 3)) & 255 for k in range(SIZE)) for i in range(N)]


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


def reg(r, v):
    return '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>PQ+%d\n' % (v.to_bytes(4, 'little').hex().upper(), 8 * r)


def program():
    body = M.PRELUDE
    for k in range(1, 6):
        body += M.mapping(0, 0xFFFF0000 + k * 0x1000, 0xFFFFF0 + k, AM | M.X | R)
    body += M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)
    body += M.mapping(0, 0xFFFC1000, 0xE00048, AM | W | R)      # slot 9
    body += M.mapping(0, 0xFFFC2000, 0xE00078, AM | W | R)      # slot 15
    for p in range(PAGES):
        body += M.mapping(0, 0xFFF00000 + p * 0x1000, p, AM | W | R)
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'
    for a, data in list(zip(SRC, DATA)) + [(DC, b'\xa5' * SIZE)]:
        for i in range(0, len(data), 4):
            body += '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>$%08X\n' % (data[i:i + 4].hex().upper(), 0xFFF00000 + a + i)
    res = [0]
    lab = [0]

    def keep(addr):
        t = '\t\tLDQ\t\t>%s\n\t\tSTQ\t\t>RES+%d\n' % (addr, 4 * res[0])
        res[0] += 1
        return t

    status = lambda: keep('PQ+16')
    irq = lambda: keep('MAP+48')

    def wait():
        lab[0] += 1
        return 'W%d\t\tLDA\t\t>PQ+16\n\t\tBITA\t#$02\n\t\tBEQ\t\tW%d\n' % (lab[0], lab[0])

    def sources(addrs, coefs):
        return reg(4, len(addrs)) + ''.join(reg(16 + i, a // 64) + reg(32 + i, c) for i, (a, c) in enumerate(zip(addrs, coefs)))

    body += keep('PQ+0') + status()
    body += reg(3, 1) + sources(SRC, [1 | (1 << i) << 8 for i in range(N)]) + reg(5, LINES) + reg(6, DP // 64) + reg(7, DQ // 64)
    body += keep('PQ+152') + irq() + reg(1, 0x31) + wait() + status() + irq() + reg(2, 2) + irq()
    # check : P and Q among the sources
    body += sources(SRC + [DP, DQ], [1 | (1 << i) << 8 for i in range(N)] + [1, 1 << 8]) + reg(6, DC // 64) + reg(1, 0x35) + wait() + status() + reg(2, 2)
    # the source 2 lost : from the others and P
    body += sources([SRC[0], SRC[1], DP, SRC[3]], [1] * 4) + reg(6, DR // 64) + reg(1, 0x11) + wait() + status() + reg(2, 2)
    body += reg(4, 0) + reg(1, 0x11) + status() + reg(2, 2)     # refused
    # a long computation : registers kept, then aborted
    body += sources([0] * 16, [1] * 16) + reg(5, 0xFFFF) + reg(6, DC // 64) + reg(1, 0x11) + status() + reg(4, 3) + keep('PQ+32')
    body += reg(1, 2) + status() + irq()
    body += 'END\t\tBRA\t\tEND\n'
    equ = 'LCTRL\tEQU\t$FFFE1021\nPQ\t\tEQU\t$FFFC1000\nMAP\t\tEQU\t$FFFC2000\n'
    return body + M.EQUS + equ + M.VECT, res[0]


asm, nres = program()
tmp, elf = M.build(asm)
if tmp is None:
    sys.exit(elf)
res, dump = (os.path.join(tmp, n) for n in ('res.bin', 'mem.bin'))
open(os.path.join(tmp, 's.ini'), 'w').write(
    'set cpu extbase=F00000000\nset cpu extmem=1\nset comp enable\nset comp noiommu\nset comp mem=1\nload %s\nreset\ngo\ndump %s %X-%X\n'
    'dump %s 0-%X\nquit\n' % (elf, res, M.RESULT, M.RESULT + 4 * nres - 1, dump, PAGES * 0x1000 - 1))
r = subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=300)
if '-v' in sys.argv:
    print(r.stdout, r.stderr, tmp)
bad = checks = 0


def check(label, got, want):
    global bad, checks
    checks += 1
    if got != want:
        bad += 1
        print('FAIL %s : %s, expected %s' % (label, got if not isinstance(got, bytes) else got[:8].hex(),
                                            want if not isinstance(want, bytes) else want[:8].hex()))
    elif '-v' in sys.argv:
        print('ok   %s' % label)


m = open(dump, 'rb').read()
res = open(res, 'rb').read()
v = [int.from_bytes(res[4 * i:4 * i + 4], 'little') for i in range(nres)]
for (label, want), got in zip((('ID', 0x50513637), ('STATUS at reset', 0), ('source 3', SRC[3] // 64), ('no interrupt yet', 0),
                               ('done, P and Q not zero', 0x0E), ('interrupt : bit 8', 0x100), ('interrupt cleared', 0),
                               ('check : parities consistent', 0x02), ('rebuild done', 0x06), ('no source : refused', 0x12),
                               ('busy', 0x01), ('NSRC kept while busy', 16), ('aborted', 0x22), ('interrupt of the abort', 0x100)), v):
    check(label, got, want)
check('number of results', nres, 14)
check('P', m[DP:DP + SIZE], combine([1] * N, DATA))
check('Q', m[DQ:DQ + SIZE], combine([1 << i for i in range(N)], DATA))
check('the check and the aborted command write nothing', m[DC:DC + SIZE], b'\xa5' * SIZE)
check('the lost block', m[DR:DR + SIZE], DATA[2])
print('%d checks, %d failed' % (checks, bad))
sys.exit(1 if bad else 0)
