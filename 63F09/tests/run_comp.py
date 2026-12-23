#!/usr/bin/env python3
"""run_comp.py [-v] : the companion FPGA behind the link (m63f09_comp.c), 32-bit mode, MMU on to reach its 36-bit space.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

LINK_STATUS and LINK_CTRL, without and with SET COMP ENABLE ; the map (slot 15) ; an absent block ; the memory of the companion ;
the registers written byte by byte ; the accesses out of the memory ; the reset of the companion by RST_n.
"""
import os, subprocess, sys, tempfile, types

HERE = os.path.dirname(os.path.abspath(__file__))
argv, sys.argv = sys.argv, [sys.argv[0]]
M = types.ModuleType('run_mmu')  # the helpers of run_mmu.py (assembler, mapping of the pages), without its cases
M.__file__ = os.path.join(HERE, 'run_mmu.py')
exec(open(M.__file__).read().split('\nbad = 0\n')[0], M.__dict__)
sys.argv = argv

AM, W, R = M.AM, M.W, M.R
N = 64


def program():
    body = M.PRELUDE + M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)      # control page of the AMC
    body += M.mapping(0, 0xFFFC1000, 0xE00078, AM | W | R)      # slot 15 of the companion
    body += M.mapping(0, 0xFFFC2000, 0xE00048, AM | W | R)      # slot 9 (no block)
    body += M.mapping(0, 0xFFFC3000, 0x000000, AM | W | R)      # companion memory
    body += M.mapping(0, 0xFFFC4000, 0x001000, AM | W | R)      # 16 MB : out of a memory of 16 MB
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n'
    res = [0]

    def byte(src):
        out = '\t\tLDA\t\t>%s\n\t\tSTA\t\t>RES+%d\n' % (src, res[0])
        res[0] += 1
        return out

    def long(src):
        out = '\t\tLDQ\t\t>%s\n\t\tSTQ\t\t>RES+%d\n' % (src, res[0])
        res[0] += 4
        return out

    def store(dst, v):
        return '\t\tLDQ\t\t#$%08X\n\t\tSTQ\t\t>%s\n' % (v, dst)

    body += byte('LSTAT')                                       # 00 : in reset
    body += '\t\tLDA\t\t#$02\n\t\tSTA\t\t>LCTRL\n' + byte('LSTAT') + byte('LCTRL')     # released
    body += '\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n' + byte('LCTRL')                     # LINK_EN
    body += long('SLOT15') + long('SLOT15+8')                   # identification, size (byte of lowest address = bits 7-0)
    body += long('SLOT0')                                       # an empty slot
    body += store('MEM+$10', 0x12345678) + long('MEM+$10')
    body += store('OUT', 0xCAFEF00D) + long('OUT')              # out of the memory : lost, reads $FF
    body += long('SLOT15+16') + long('SLOT15+24') + long('SLOT15+40')   # flag, address, count
    body += '\t\tLDA\t\t#1\n\t\tSTA\t\t>SLOT15+16\n' + byte('SLOT15+16')  # one byte : not yet written
    body += '\t\tCLRA\n\t\tSTA\t\t>SLOT15+17\n\t\tSTA\t\t>SLOT15+18\n' + byte('SLOT15+16')
    body += '\t\tSTA\t\t>SLOT15+19\n' + byte('SLOT15+16') + long('SLOT15+40')          # the fourth byte : written
    body += '\t\tCLR\t\t>LCTRL\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'
    body += long('MEM+$10')                                     # the memory keeps its content in the model
    body += '\t\tLDA\t\t#$5A\n\t\tSTA\t\t>RES+%d\nEND\t\tBRA\t\tEND\n' % res[0]
    equ = ('LSTAT\tEQU\t$FFFE1020\nLCTRL\tEQU\t$FFFE1021\nSLOT15\tEQU\t$FFFC1000\nSLOT0\tEQU\t$FFFC2000\n'
           'MEM\tEQU\t$FFFC3000\nOUT\tEQU\t$FFFC4000\n')
    return body + M.EQUS + equ + M.VECT


def le(v):
    return v.to_bytes(4, 'little')


WANT = (bytes([0x00, 0x03, 0x02, 0x03]) + le(0x63F71001) + le(16) + le(0xFFFFFFFF) + bytes.fromhex('12345678')
        + b'\xff' * 4 + le(1) + le(0x01000000) + le(8) + bytes([1, 1, 0]) + le(0) + bytes.fromhex('12345678') + b'\x5a')
# without the companion : no status, LINK_EN stays 0, the 36-bit pages answer nothing
NONE = bytes([0x00, 0x00, 0x02, 0x02])


def run(tmp, elf, enable):
    out = os.path.join(tmp, 'sim.bin')
    if os.path.exists(out):
        os.remove(out)
    setup = 'set comp enable\nset comp mem=16\n' if enable else ''
    open(os.path.join(tmp, 's.ini'), 'w').write('set cpu extbase=F00000000\nset cpu extmem=1\nset mmu legacy\n%sload %s\nreset\ngo\ndump %s %X-%X\nquit\n'
                                               % (setup, elf, out, M.RESULT, M.RESULT + N - 1))
    r = subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=120)
    if '-v' in sys.argv:
        print(r.stdout)
    return open(out, 'rb').read() if os.path.exists(out) else b''


tmp, elf = M.build(program())
if tmp is None:
    sys.exit(elf)
bad = 0
for label, enable, want in (('companion', True, WANT), ('no companion', False, NONE)):
    got = run(tmp, elf, enable)[:len(want)]
    ok = got == want
    print('%s: %s' % (label, 'OK (%d bytes)' % len(want) if ok else 'FAIL\n  got  %s\n  want %s' % (got.hex(), want.hex())))
    bad += not ok
sys.exit(1 if bad else 0)
