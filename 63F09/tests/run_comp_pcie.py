#!/usr/bin/env python3
"""run_comp_pcie.py [-v] : the PCIe 63F70 of the companion (m63f09_pcie.c) with its test card : the root port and the card by the
ECAM window, the sizing of a BAR, the memory and I/O windows, DMA of the card both ways, MSI, INTx.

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

PAGES = [(0xFFFC1000, 0xE00010),        # registers : slot 2
         (0xFFFC2000, 0xC00000),        # ECAM : the root port
         (0xFFFC3000, 0xC00100),        # ECAM : bus 1 device 0 function 0
         (0xFFFC4000, 0xC20000),        # memory 32 bits : BAR0
         (0xFFF01000, 0xA00000),        # memory 64 bits : BAR2
         (0xFFF02000, 0xC10000),        # I/O : BAR4
         (0xFFF03000, 0x000002),        # memory of the companion at $2000
         (0xFFF04000, 0xC00101)]        # ECAM : function 1
REG, ROOT, DEV, BAR0, BAR2, IO, MEM, FN1 = [v for v, p in PAGES]


def program():
    body = M.PRELUDE
    for k in (1, 2, 3):
        body += M.mapping(0, 0xFFFF0000 + k * 0x1000, 0xFFFFF0 + k, AM | M.X | R)
    body += M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)
    for v, p in PAGES:
        body += M.mapping(0, v, p, AM | W | R)
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'
    want, names = [], []

    def order(a):
        return 'big' if a & ~0xFFF in (REG, 0xFFFC5000) else 'little'     # 0xFFFC5000 : slot 15

    n = [0]

    def wr(a, v):                       # a word of 32 bits : big endian in the adapter, little in the card
        return '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>$%08X\n' % (v.to_bytes(4, order(a)).hex().upper(), a)

    def byte(a, v):
        return '\t\tLDA\t\t#$%02X\n\t\tSTA\t\t>$%08X\n' % (v, a)

    def keep(name, a, v):
        names.append(name)
        want.append(v)
        orders.append(order(a))
        t = '\t\tLDQ\t\t>$%08X\n\t\tSTQ\t\t>RES+%d\n' % (a, 4 * n[0])
        n[0] += 1
        return t

    def reg(r, v):
        return wr(REG + 8 * r, v)

    wait_n = [0]

    def wait():                         # the card acts 2 us later
        wait_n[0] += 1
        return '\t\tLDX\t\t#$00000100\nW%d\t\tLEAX\t-1,X\n\t\tBNE\t\tW%d\n' % (wait_n[0], wait_n[0])

    body += keep('ID', REG, 0x63F70001)
    body += keep('STATUS', REG + 8, 0x06)
    body += keep('a window not enabled', ROOT, 0xFFFFFFFF)
    body += reg(2, 15)
    body += keep('the root port', ROOT, 0x901110EE)
    body += keep('the card', DEV, 0xABCD10EE)
    body += keep('function 1', FN1, 0xFFFFFFFF)
    body += keep('BAR0 before the command register', BAR0, 0xFFFFFFFF)
    body += byte(DEV + 4, 7)
    body += wr(DEV + 0x10, 0xFFFFFFFF) + keep('BAR0 sized', DEV + 0x10, 0xFFFF0000) + wr(DEV + 0x10, 0xE0000000)
    body += wr(DEV + 0x18, 0xFFFFFFFF) + keep('BAR2 sized', DEV + 0x18, 0xFFFF000C) + wr(DEV + 0x18, 0)
    body += wr(BAR0 + 0x40, 0x12345678) + keep('BAR0 written', BAR0 + 0x40, 0x12345678)
    body += wr(BAR2 + 0x80, 0xCAFEF00D) + keep('BAR2 written', BAR2 + 0x80, 0xCAFEF00D)
    body += wr(IO + 4, 0x0BADBEEF) + keep('I/O written', IO + 4, 0x0BADBEEF)
    body += keep('outside the BARs', BAR2 + 0, 0)       # BAR2 is memory of its own : still zero
    # DMA write by the card, then its MSI
    body += reg(50, 1 << 5)
    body += wr(BAR0 + 0xF10, 0x2000) + wr(BAR0 + 0xF14, 0) + wr(BAR0 + 0xF18, 4) + wr(BAR0 + 0xF1C, 0x10203040)
    body += wr(BAR0 + 0xF20, 1) + wr(BAR0 + 0xF00, 5) + wait()
    for i in range(4):
        body += keep('DMA write, word %d' % i, MEM + 4 * i, 0x10203040 + 0x01010101 * i)
    body += keep('MSI pending', REG + 8 * 48, 1 << 5) + keep('MSI data', REG + 8 * 53, 5) + keep('interrupts', REG + 8 * 60, 1)
    body += keep('slot 15, sources', 0xFFFC5000 + 48, 1 << 2)
    body += reg(48, 1 << 5) + keep('MSI cleared', REG + 8 * 60, 0)
    # DMA read by the card of what the processor wrote
    body += wr(MEM + 0x100, 0x55AA1234) + wr(BAR0 + 0xF10, 0x2100) + wr(BAR0 + 0xF18, 1) + wr(BAR0 + 0xF24, 1) + wait()
    body += keep('DMA read', BAR0 + 0x800, 0x55AA1234) + keep('reads done', BAR0 + 0xF28, 1)
    # INTx
    body += reg(59, 1) + wr(BAR0 + 0xF04, 3) + wait() + keep('INTA asserted', REG + 8 * 58, 1) + keep('interrupts INTx', REG + 8 * 60, 2)
    body += wr(BAR0 + 0xF04, 4) + wait() + keep('INTA released', REG + 8 * 58, 0)
    # a write in the hole of the bus is dropped ; the link down
    body += wr(BAR0 + 0xF10, 0xD0000000) + wr(BAR0 + 0xF20, 1) + wait() + keep('dropped', REG + 8 * 55, 1)
    body += reg(6, 0) + keep('link down : the card', DEV, 0xFFFFFFFF) + keep('link down : the root port', ROOT, 0x901110EE)
    body += keep('link down : STATUS', REG + 8, 0x04)
    body += 'END\t\tBRA\t\tEND\n'
    body = body.replace(M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R),
                        M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R) + M.mapping(0, 0xFFFC5000, 0xE00078, AM | W | R), 1)
    equ = 'LCTRL\tEQU\t$FFFE1021\n'
    return body + M.EQUS + equ + M.VECT, names, want


orders = []
asm, names, want = program()
tmp, elf = M.build(asm)
if tmp is None:
    sys.exit(elf)
res = os.path.join(tmp, 'res.bin')
open(os.path.join(tmp, 's.ini'), 'w').write(
    'set cpu extbase=F00000000\nset cpu extmem=1\nset comp enable\nset comp noiommu\nset comp mem=1\nset pcie card\nload %s\n'
    'reset\ngo\ndump %s %X-%X\nquit\n' % (elf, res, M.RESULT, M.RESULT + 4 * len(want) - 1))
r = subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=300)
if '-v' in sys.argv:
    print(r.stdout, r.stderr, tmp)
got = open(res, 'rb').read() if os.path.exists(res) else b''
bad = 0
for i, (name, w) in enumerate(zip(names, want)):
    g = int.from_bytes(got[4 * i:4 * i + 4], orders[i]) if len(got) >= 4 * i + 4 else None
    if g != w:
        bad += 1
        print('FAIL %s : %s, expected %08X' % (name, None if g is None else '%08X' % g, w))
    elif '-v' in sys.argv:
        print('ok   %s' % name)
print('%d checks, %d failed' % (len(want), bad))
sys.exit(1 if bad else 0)
