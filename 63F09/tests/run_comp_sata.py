#!/usr/bin/env python3
"""run_comp_sata.py [-v] : the SATA hosts 63F98 of the companion (m63f09_sata.c) with a disk image : commands by the registers
(IDENTIFY, READ and WRITE NCQ, an error and the log), then by the ring (a list, a write, TRIM, FLUSH, a bad descriptor, an error).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude
"""
import os, struct, subprocess, sys, types

HERE = os.path.dirname(os.path.abspath(__file__))
argv, sys.argv = sys.argv, [sys.argv[0]]
M = types.ModuleType('run_mmu')         # the helpers of run_mmu.py, without its cases
M.__file__ = os.path.join(HERE, 'run_mmu.py')
exec(open(M.__file__).read().split('\nbad = 0\n')[0], M.__dict__)
sys.argv = argv
AM, W, R = M.AM, M.W, M.R

PAGES, SECTORS = 8, 64
RING, LIST, RANGES, ID, RD, WSRC, LOG = 0x0000, 0x0200, 0x0400, 0x1000, 0x2000, 0x5000, 0x6000
IMAGE = bytes((i * 37 + i // 512) & 255 for i in range(SECTORS * 512))
SRC = bytes((i * 3 + 1) & 255 for i in range(1024))

mem = {WSRC: SRC}
mem[LIST] = struct.pack('>QII', RD + 0x800, 512, 0) + struct.pack('>QII', RD + 0x1000, 1024, 0)
mem[RANGES] = (struct.pack('<Q', 20 | 2 << 48) + struct.pack('<Q', 30 | 1 << 48)).ljust(512, b'\0')


def desc(op, lba, count, addr, flags=0, nl=0):
    return struct.pack('>BBHIHHIQQ', op, flags, lba >> 32, lba & 0xFFFFFFFF, count, nl, 0, addr, 0)


DESCS = [desc(0, 5, 3, LIST, 1, 2),           # READ, two buffers
         desc(1, 40, 2, WSRC),                # WRITE
         desc(4, 0, 1, RANGES),               # TRIM
         desc(3, 0, 0, 0),                    # FLUSH
         desc(0, 1, 1, RD + 2),               # not aligned
         desc(0, SECTORS - 1, 2, RD),         # beyond the end
         desc(2, 0, 0, ID + 0x200)]           # IDENTIFY
for i, d in enumerate(DESCS):
    mem[RING + 32 * i] = d[:24]


def reg(r, v):
    return '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>SATA+%d\n' % (v.to_bytes(4, 'little').hex().upper(), 8 * r)


def program():
    body = M.PRELUDE
    for k in range(1, 6):
        body += M.mapping(0, 0xFFFF0000 + k * 0x1000, 0xFFFFF0 + k, AM | M.X | R)
    body += M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)
    body += M.mapping(0, 0xFFFC1000, 0xE00000, AM | W | R)      # slot 0
    for p in range(PAGES):
        body += M.mapping(0, 0xFFF00000 + p * 0x1000, p, AM | W | R)
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'
    for a in sorted(mem):
        data = mem[a]
        for i in range(0, len(data), 4):
            body += '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>$%08X\n' % (data[i:i + 4].hex().upper(), 0xFFF00000 + a + i)
    res = [0]

    def keep(r):
        t = '\t\tLDQ\t\t>SATA+%d\n\t\tSTQ\t\t>RES+%d\n' % (8 * r, 4 * res[0])
        res[0] += 1
        return t

    def cmd(op, tag, lba, count, addr):
        return reg(0x10, op | tag << 8) + reg(0x11, lba) + reg(0x12, 0) + reg(0x13, count) + reg(0x14, addr) + reg(0x15, 0)

    def idle(label):
        return '%s\t\tLDA\t\t>SATA+16\n\t\tBITA\t#$05\n\t\tBNE\t\t%s\n' % (label, label)

    body += keep(0) + keep(2) + reg(4, 0x7F)
    body += cmd(2, 0, 0, 0, ID) + idle('W1') + keep(8)
    body += cmd(0, 3, 7, 4, RD) + cmd(1, 9, 50, 2, WSRC) + idle('W2') + keep(5) + keep(6)
    body += reg(6, 0xFFFFFFFF) + cmd(0, 4, SECTORS, 1, RD)
    body += 'W3\t\tLDA\t\t>SATA+16\n\t\tBITA\t#$02\n\t\tBEQ\t\tW3\n' + keep(5) + keep(3)
    body += cmd(5, 0, 0, 1, LOG) + 'W4\t\tLDA\t\t>SATA+16\n\t\tBITA\t#$07\n\t\tBNE\t\tW4\n' + keep(5) + keep(7)
    body += reg(3, 0x7F) + keep(3)
    # the ring : 16 entries
    body += reg(0x18, RING) + reg(0x19, 0) + reg(0x1A, 16) + reg(0x1F, 0) + reg(0x1D, 0x00012001) + reg(0x1B, len(DESCS))
    body += 'W5\t\tLDA\t\t>SATA+224\n\t\tCMPA\t#%d\n\t\tBNE\t\tW5\n' % len(DESCS)          # SQ_TAIL
    body += keep(0x1C) + keep(3) + keep(0x1D) + keep(0x20) + keep(0x21) + keep(0x22)
    body += 'END\t\tBRA\t\tEND\n'
    equ = 'LCTRL\tEQU\t$FFFE1021\nSATA\tEQU\t$FFFC1000\n'
    return body + M.EQUS + equ + M.VECT, res[0]


asm, nres = program()
tmp, elf = M.build(asm)
if tmp is None:
    sys.exit(elf)
res, dump, img = (os.path.join(tmp, n) for n in ('res.bin', 'mem.bin', 'disk.img'))
open(img, 'wb').write(IMAGE)
open(os.path.join(tmp, 's.ini'), 'w').write(
    'set cpu extbase=F00000000\nset cpu extmem=1\nset comp enable\nset comp noiommu\nset comp mem=1\nattach sata0 %s\nload %s\n'
    'reset\ngo\ndump %s %X-%X\ndump %s 0-%X\nquit\n' % (img, elf, res, M.RESULT, M.RESULT + 4 * nres - 1, dump, PAGES * 0x1000 - 1))
r = subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=300)
if '-v' in sys.argv:
    print(r.stdout, r.stderr, tmp)
bad = checks = 0


def check(label, got, want):
    global bad, checks
    checks += 1
    if got != want:
        bad += 1
        if isinstance(got, bytes):
            k = next((k for k in range(min(len(got), len(want))) if got[k] != want[k]), 0)
            got, want = 'byte %d : %s' % (k, got[k:k + 8].hex()), want[k:k + 8].hex()
        print('FAIL %s : %s, expected %s' % (label, got, want))
    elif '-v' in sys.argv:
        print('ok   %s' % label)


m = open(dump, 'rb').read()
res = open(res, 'rb').read()
img = open(img, 'rb').read()
v = [int.from_bytes(res[4 * i:4 * i + 4], 'little') for i in range(nres)]
names = ('ID', 'STATUS', 'NQ_STATUS', 'SACTIVE after two commands', 'DONE_TAGS', 'SACTIVE stopped', 'IRQ_STATUS stopped',
         'SACTIVE after the log', 'ABORT_TAGS', 'IRQ_STATUS cleared', 'SQ_TAIL', 'IRQ_STATUS of the ring', 'RING', 'N_CMD',
         'N_DONE', 'N_ERR')
wants = (0x63F98001, 0x68, 0x50, 0, 0x208, 0x10, None, 0, 0x10, 0, len(DESCS), None, 0x12001, 5, 4, 2)
for n, g, w in zip(names, v, wants):
    if w is not None:
        check(n, g, w)
check('IRQ error', v[6] & 0x04, 0x04)
check('IRQ of the ring', v[11] & 0x2F, 0x2F)

word = lambda at, k: struct.unpack('<H', m[at + 2 * k:at + 2 * k + 2])[0]
check('IDENTIFY sectors', word(ID, 100), SECTORS)
check('IDENTIFY NCQ', word(ID, 76) & 0x100, 0x100)
check('IDENTIFY by the ring', m[ID + 0x200:ID + 0x400], m[ID:ID + 0x200])
check('READ by the registers', m[RD:RD + 0x800], IMAGE[7 * 512:11 * 512])
check('log of the errors', m[LOG:LOG + 4], bytes([4, 0, 0x41, 0x10]))
check('READ, first buffer', m[RD + 0x800:RD + 0xA00], IMAGE[5 * 512:6 * 512])
check('READ, second buffer', m[RD + 0x1000:RD + 0x1400], IMAGE[6 * 512:8 * 512])
want = bytearray(IMAGE)
want[50 * 512:52 * 512] = SRC
want[40 * 512:42 * 512] = SRC
want[20 * 512:22 * 512] = bytes(1024)
want[30 * 512:31 * 512] = bytes(512)
check('the image after the writes', img, bytes(want))
statuses = (0x80005000, 0x80005000, 0x80005000, 0x80005000, 0x80030000, 0x80014110, 0x80005000)
sizes = (1536, 1024, 0, 0, 0, 0, 0)
for i, (s, n) in enumerate(zip(statuses, sizes)):
    check('status of the descriptor %d' % i, struct.unpack('>II', m[RING + 32 * i + 24:RING + 32 * i + 32]), (s, n))
print('%d checks, %d failed' % (checks, bad))
sys.exit(1 if bad else 0)
