#!/usr/bin/env python3
"""run_comp_atapi.py [-v] : an optical drive on a SATA host 63F98 of the companion (SET SATA0 CDROM) : signature, IDENTIFY PACKET DEVICE,
PACKET (sense, inquiry, capacity, reads, writes, errors, eject), a command that cannot end and ENGINE_RESET.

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

PAGES, BLOCKS = 8, 16
ID, SENSE, INQ, CAP, RD, SHORT, WSRC, BACK, GUARD = 0x1000, 0x1200, 0x1300, 0x1400, 0x2000, 0x3000, 0x4000, 0x5000, 0x1500
IMAGE = bytes((i * 37 + i // 2048) & 255 for i in range(BLOCKS * 2048))
SRC = bytes((i * 3 + 1) & 255 for i in range(2048))
mem = {WSRC: SRC}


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
    lab = [0]

    def keep(r):
        t = '\t\tLDQ\t\t>SATA+%d\n\t\tSTQ\t\t>RES+%d\n' % (8 * r, 4 * res[0])
        res[0] += 1
        return t

    def cmd(op, cdb=b'', count=0, addr=0):
        lab[0] += 1
        t = ''
        cdb = cdb.ljust(12, b'\0')
        for i in range(3):
            t += reg(0x0C + i, int.from_bytes(cdb[4 * i:4 * i + 4], 'big'))
        t += reg(0x10, op) + reg(0x13, count) + reg(0x14, addr) + reg(0x15, 0)
        t += 'C%d\t\tLDA\t\t>SATA+24\n\t\tBITA\t#$02\n\t\tBEQ\t\tC%d\n' % (lab[0], lab[0])
        return t + reg(3, 0x02) + keep(8) + keep(0x0A)

    def rw(code, lba, n):
        return struct.pack('>BBIBHB', code, 0, lba, 0, n, 0)

    WR = 6 | 1 << 17
    body += keep(9) + reg(4, 0x7F)
    body += cmd(2, addr=ID)                                     # IDENTIFY DEVICE : aborted
    body += cmd(7, addr=ID)                                     # IDENTIFY PACKET DEVICE
    body += cmd(6, b'')                                         # TEST UNIT READY : unit attention
    body += cmd(6, b'\x03\0\0\0\x12', 18, SENSE)
    body += cmd(6, b'')
    body += cmd(6, b'\x12\0\0\0\x60', 96, INQ)
    body += cmd(6, b'\x25', 8, CAP)
    body += cmd(6, rw(0x28, 3, 2), 4096, RD)
    body += cmd(6, rw(0x28, 5, 2), 2048, SHORT)                 # buffer too small
    body += cmd(WR, rw(0x2A, 9, 1), 2048, WSRC)
    body += cmd(6, rw(0x28, 9, 1), 2048, BACK)
    body += cmd(WR, rw(0x2A, BLOCKS, 1), 2048, WSRC)            # beyond the end : a blank part, the image grows
    body += cmd(6, rw(0x28, BLOCKS + 5, 1), 2048, SHORT)        # out of range
    body += cmd(6, b'\xFF')                                     # unknown operation
    body += cmd(6, b'\x1B\0\0\0\x02')                           # eject
    body += cmd(6, b'')                                         # no medium
    body += keep(2)
    # a write which asks for more than the buffer : never ends ; ENGINE_RESET drops it
    body += reg(0x0C, int.from_bytes(b'\x55\x10\0\0', 'big')) + reg(0x0D, 0) + reg(0x0E, 0x20000000)
    body += reg(0x10, WR) + reg(0x13, 8) + reg(0x14, WSRC) + reg(0x15, 0)
    body += '\t\tLDX\t\t#20000\nD1\t\tLEAX\t-1,X\n\t\tBNE\t\tD1\n' + keep(2) + keep(3) + reg(1, 0xC1) + reg(1, 0xC0) + keep(2)
    body += 'END\t\tBRA\t\tEND\n'
    equ = 'LCTRL\tEQU\t$FFFE1021\nSATA\tEQU\t$FFFC1000\n'
    return body + M.EQUS + equ + M.VECT, res[0]


asm, nres = program()
tmp, elf = M.build(asm)
if tmp is None:
    sys.exit(elf)
res, dump, img = (os.path.join(tmp, n) for n in ('res.bin', 'mem.bin', 'disc.iso'))
open(img, 'wb').write(IMAGE)
open(os.path.join(tmp, 's.ini'), 'w').write(
    'set cpu extbase=F00000000\nset cpu extmem=1\nset comp enable\nset comp noiommu\nset comp mem=1\nset sata0 cdrom\nattach sata0 %s\nload %s\n'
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
check('signature', v[0], 0xEB140101)
want = (('IDENTIFY DEVICE', 0x0451, None), ('IDENTIFY PACKET DEVICE', 0x50, None), ('unit attention', 0x6051, 0),
        ('REQUEST SENSE', 0x50, 20), ('TEST UNIT READY', 0x50, 0), ('INQUIRY', 0x50, 36), ('READ CAPACITY', 0x50, 8),
        ('READ 2 blocks', 0x50, 4096), ('READ, buffer too small', 0x50, 2048), ('WRITE', 0x50, 2048), ('READ back', 0x50, 2048),
        ('WRITE past the end', 0x50, 2048), ('READ out of range', 0x5051, 0), ('unknown operation', 0x5051, 0), ('eject', 0x50, 0),
        ('no medium', 0x2051, 0))
for i, (n, st, x) in enumerate(want):
    check(n + ' : status', v[1 + 2 * i], st)
    if x is not None:
        check(n + ' : bytes', v[2 + 2 * i], x)
k = 1 + 2 * len(want)
check('STATUS at the end of the commands', v[k], 0x68)
check('write larger than the buffer : still busy', v[k + 1] & 1, 1)
check('write larger than the buffer : no end', v[k + 2] & 2, 0)
check('after ENGINE_RESET', v[k + 3] & 1, 0)
check('IDENTIFY PACKET word 0', struct.unpack('<H', m[ID:ID + 2])[0], 0x85C0)
check('sense : unit attention', (m[SENSE + 2], m[SENSE + 12]), (6, 0x28))
check('INQUIRY', m[INQ:INQ + 2] + m[INQ + 8:INQ + 12], b'\x05\x80SIMH')
check('INQUIRY, nothing beyond', m[INQ + 36:INQ + 96], bytes(60))
check('capacity', struct.unpack('>II', m[CAP:CAP + 8]), (BLOCKS - 1, 2048))
check('READ', m[RD:RD + 4096], IMAGE[3 * 2048:5 * 2048])
check('READ, buffer too small', m[SHORT:SHORT + 2048], IMAGE[5 * 2048:6 * 2048])
check('nothing beyond the short buffer', m[SHORT + 2048:SHORT + 4096], bytes(2048))
check('READ back', m[BACK:BACK + 2048], SRC)
want = bytearray(IMAGE) + SRC
want[9 * 2048:10 * 2048] = SRC
check('the image after the writes', img, bytes(want))
print('%d checks, %d failed' % (checks, bad))
sys.exit(1 if bad else 0)
