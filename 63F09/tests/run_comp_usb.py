#!/usr/bin/env python3
"""run_comp_usb.py [-v] : the USB host 63F60 of the companion (m63f09_usb.c) driven as EHCI : the root port, the enumeration of
the hub (control transfers on the asynchronous list), its port 1, the enumeration of the keyboard behind it (split), two reports
of a key on the periodic list, a STALL, a device that does not answer, the interrupt and HCRESET.

A program of the 63F09 runs a script (write, wait, read) on registers and descriptors in the memory of the companion.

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

REG, SUM, MEM = 0xFFFC1000, 0xFFFC2000, 0xFFF01000      # slot 8, slot 15, memory of the companion at $2000
QH, TD, BUF, FL, IQH, ITD = 0x2000, 0x2100, 0x3000, 0x4000, 0x5000, 0x5100

script, want = [], []                   # (op, address, value) ; (name, value, byte order)


def va(a):                              # the address of the processor of a byte of the memory of the companion
    return MEM + a - 0x2000


def wr(a, v):
    script.append((1, a, v))


def reg(r, v):
    wr(REG + 4 * r, v)


def mem(a, v):
    wr(va(a), v)


def keep(name, a, v, order='big'):
    script.append((4, a, 0))
    want.append((name, v, order))


def rreg(name, r, v):
    keep(name, REG + 4 * r, v)


def idle(a):                            # wait until the qTD at a is not active
    script.append((2, va(a) + 8, 0x80))


def qtd(a, nxt, alt, pid, dt, n, buf, ioc=0):
    """a qTD of one page : the words that are not listed are zero"""
    for i, v in enumerate([nxt, alt, dt << 31 | n << 16 | ioc << 15 | 3 << 10 | pid << 8 | 0x80, buf, 0, 0, 0, 0, 0, 0, 0, 0, 0]):
        mem(a + 4 * i, v)


def control(dev, setup, n=0, low=False, hub=0, port=0):
    """one control transfer on the queue head of the asynchronous list ; the status of the three qTD stays at TD + $40 k"""
    chars = dev | (1 if low else 2) << 12 | 1 << 14 | 1 << 15 | (8 if low else 64) << 16
    mem(QH + 16, 1)
    mem(QH + 4, chars)
    mem(QH + 8, hub << 16 | port << 23 | 1 << 30)
    mem(QH + 20, 1)
    mem(QH + 24, 0)
    mem(BUF, int.from_bytes(setup[0:4], 'big'))
    mem(BUF + 4, int.from_bytes(setup[4:8], 'big'))
    status = TD + 0x80
    qtd(TD, TD + 0x40 if n else status, 1, 2, 0, 8, BUF)
    if n:
        qtd(TD + 0x40, status, status, 1, 1, n, BUF + 0x100)
    qtd(status, 1, 1, 0 if n else 1, 1, 0, BUF, 1)
    mem(QH + 16, TD)


def setup(t, r, v, i, n):
    return bytes([t, r, v & 255, v >> 8, i & 255, i >> 8, n & 255, n >> 8])


# ---- the registers and the root port
rreg('CAPLENGTH', 0, 0x01000010)
rreg('ID', 3, 0x63F60001)
rreg('X_CTRL at reset', 24, 7)
rreg('USBSTS halted', 5, 0x1000)
rreg('PORTSC with the PHY in reset', 21, 0x1000)
reg(24, 1)
reg(20, 1)
rreg('PORTSC connected', 21, 0x1803)
rreg('port change detect', 5, 0x1004)
reg(21, 0x102)
reg(21, 0)
rreg('PORTSC enabled', 21, 0x1005)
mem(QH, QH | 2)                         # the queue head alone in its ring
reg(10, QH)
reg(6, 0x3F)
reg(5, 0x3F)
reg(4, 0x00010021)                      # RS, ASE, a threshold of one micro-frame
# ---- the hub
control(0, setup(0x80, 6, 0x100, 0, 18), 18)
idle(TD + 0x80)
keep('hub : device descriptor', va(BUF + 0x100), 0x12010002)
keep('hub : vendor, product', va(BUF + 0x108), 0x51042581)
keep('hub : bytes left of the data', va(TD + 0x48), 0x00000D00)
control(0, setup(0, 5, 1, 0, 0))
idle(TD + 0x80)
control(1, setup(0, 9, 1, 0, 0))
idle(TD + 0x80)
control(1, setup(0x23, 3, 8, 1, 0))     # power of the port 1
idle(TD + 0x80)
control(1, setup(0x23, 3, 4, 1, 0))     # reset of the port 1
idle(TD + 0x80)
control(1, setup(0xA3, 0, 0, 1, 4), 4)
idle(TD + 0x80)
keep('hub : status of the port 1', va(BUF + 0x100), 0x03031100)
# ---- the keyboard, low speed behind the hub
kbd = dict(low=True, hub=1, port=1)
control(0, setup(0x80, 6, 0x100, 0, 8), 8, **kbd)
idle(TD + 0x80)
keep('keyboard : device descriptor', va(BUF + 0x100), 0x12011001)
control(0, setup(0, 5, 2, 0, 0), **kbd)
idle(TD + 0x80)
control(2, setup(0, 9, 1, 0, 0), **kbd)
idle(TD + 0x80)
# ---- two reports on the periodic list
reg(5, 0x3F)
mem(IQH, 1)
mem(IQH + 4, 2 | 1 << 8 | 1 << 12 | 8 << 16)
mem(IQH + 8, 0x01 | 0x1C << 8 | 1 << 16 | 1 << 23 | 1 << 30)
mem(IQH + 20, 1)
mem(IQH + 24, 0)
qtd(ITD, ITD + 0x40, 1, 1, 0, 8, BUF + 0x200, 1)
qtd(ITD + 0x40, 1, 1, 1, 0, 8, BUF + 0x300, 1)
mem(IQH + 16, ITD)
script.append((5, va(FL), IQH | 2))
reg(9, FL)
reg(4, 0x00010031)                      # and PSE
idle(ITD + 0x40)
keep('key pressed : modifiers, first code', va(BUF + 0x200), 0x00000400)
keep('key released', va(BUF + 0x300), 0)
keep('USBSTS', REG + 20, 0xE001)
keep('slot 15, sources', SUM + 48, 0x80, 'little')
reg(5, 0x3F)
keep('USBSTS cleared', REG + 20, 0xE000)
keep('slot 15, quiet', SUM + 48, 0, 'little')
# ---- errors
control(1, setup(0xC0, 0x55, 0, 0, 4), 4)
script.append((2, va(TD + 0x48), 0x80))
keep('STALL : the data qTD halted', va(TD + 0x48), 0x80040000 | 0x0D00 - 0x0000 | 0x40)
keep('STALL : USBERRINT', REG + 20, 0xE002)
reg(5, 0x3F)
control(9, setup(0x80, 6, 0x100, 0, 18), 18)
script.append((2, va(TD + 8), 0x80))
keep('no device : halted, XactErr', va(TD + 8), 0x00080000 | 0x0200 | 0x48)
reg(5, 0x3F)
control(2, setup(0x80, 6, 0x100, 0, 8), 8, low=True, hub=5, port=1)
script.append((2, va(TD + 8), 0x80))
keep('split to another hub : nobody', va(TD + 8), 0x00080000 | 0x0200 | 0x48)
reg(4, 0x00000002)                      # HCRESET
keep('HCRESET : USBCMD', REG + 16, 0x00080000)


def program():
    body = M.PRELUDE
    for k in (1, 2, 3):
        body += M.mapping(0, 0xFFFF0000 + k * 0x1000, 0xFFFFF0 + k, AM | M.X | R)
    body += M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)
    body += M.mapping(0, REG, 0xE00040, AM | W | R) + M.mapping(0, SUM, 0xE00078, AM | W | R)
    for k in range(4):
        body += M.mapping(0, MEM + 0x1000 * k, 2 + k, AM | W | R)
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'
    # X : the script, U : the results
    body += '''\t\tLDX\t\t#TABLE
\t\tLDU\t\t#RES
NEXT\t\tLDA\t\t,X
\t\tBEQ\t\tEND
\t\tLDY\t\t1,X
\t\tCMPA\t#4
\t\tBEQ\t\tDOREAD
\t\tCMPA\t#2
\t\tBEQ\t\tDOWAIT
\t\tCMPA\t#5
\t\tBEQ\t\tDOFILL
\t\tLDQ\t\t5,X
\t\tSTQ\t\t,Y
STEP\t\tLEAX\t9,X
\t\tBRA\t\tNEXT
DOREAD\t\tLDQ\t\t,Y
\t\tSTQ\t\t,U
\t\tLEAU\t4,U
\t\tBRA\t\tSTEP
DOFILL\t\tLDD\t\t#1024
\t\tSTD\t\t>CNT
FILL\t\tLDQ\t\t5,X
\t\tSTQ\t\t,Y
\t\tLEAY\t4,Y
\t\tLDD\t\t>CNT
\t\tSUBD\t#1
\t\tSTD\t\t>CNT
\t\tBNE\t\tFILL
\t\tBRA\t\tSTEP
DOWAIT\t\tCLRD
\t\tSTD\t\t>CNT
WAIT\t\tLDQ\t\t,Y
\t\tANDD\t5,X
\t\tBNE\t\tBUSY
\t\tTFR\t\tW,D
\t\tANDD\t7,X
\t\tBEQ\t\tSTEP
BUSY\t\tLDD\t\t>CNT
\t\tSUBD\t#1
\t\tSTD\t\t>CNT
\t\tBNE\t\tWAIT
END\t\tBRA\t\tEND
'''
    body += 'TABLE\n'
    for op, a, v in script:
        body += '\t\tFCB\t\t%s\n' % ','.join('$%02X' % b for b in bytes([op]) + a.to_bytes(4, 'big') + v.to_bytes(4, 'big'))
    body += '\t\tFCB\t\t0\n'
    equ = 'LCTRL\tEQU\t$FFFE1021\nCNT\t\tEQU\t$FFFC0F00\n'
    return body + M.EQUS + equ + M.VECT


tmp, elf = M.build(program())
if tmp is None:
    sys.exit(elf)
res = os.path.join(tmp, 'res.bin')
open(os.path.join(tmp, 's.ini'), 'w').write(
    'set cpu extbase=F00000000\nset cpu extmem=1\nset comp enable\nset comp noiommu\nset comp mem=1\nload %s\n'
    'reset\nset usb press=04\ngo\ndump %s %X-%X\nquit\n' % (elf, res, M.RESULT, M.RESULT + 4 * len(want) - 1))
r = subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=300)
if '-v' in sys.argv:
    print(r.stdout, r.stderr, tmp)
got = open(res, 'rb').read() if os.path.exists(res) else b''
bad = 0
for i, (name, w, order) in enumerate(want):
    g = int.from_bytes(got[4 * i:4 * i + 4], order) if len(got) >= 4 * i + 4 else None
    if g != w:
        bad += 1
        print('FAIL %s : %s, expected %08X' % (name, None if g is None else '%08X' % g, w))
    elif '-v' in sys.argv:
        print('ok   %s' % name)
print('%d checks, %d failed' % (len(want), bad))
sys.exit(1 if bad else 0)
