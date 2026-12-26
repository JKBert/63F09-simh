#!/usr/bin/env python3
# Rescue stack : second page fault out of ring 0.  usage : run_rescue.py [--rtl]   (--rtl : RTL emulator given by SOC63F09)
# Copyright (C) 2026 Dr. BERTRAND Joel, Claude
import os, sys, types, subprocess
HERE = os.path.dirname(os.path.abspath(__file__))
RTL = '--rtl' in sys.argv
M = types.ModuleType('run_mmu'); M.__file__ = os.path.join(HERE, 'run_mmu.py')
sys.argv = [sys.argv[0]]
exec(open(M.__file__).read().split('\nbad = 0\n')[0], M.__dict__)
AM, W, R, X = M.AM, M.W, M.R, M.X
M.SIM = os.environ.get('M63F09', M.SIM)
TOP = 0xFFFC0E00
N = 96


def prog(s, last, rescue=TOP):
    b = M.PRELUDE + M.common_maps([0, 1]) + M.mapping(0, 0xFFFF8000, 0xFFFFF8, AM | X | R)
    b += M.mapping(1, 0x00000000, 0xFFFFC5, AM | W | R) + M.mapping(1, 0x00001000, 0xFFFFF3, AM | X | R)
    b += '\t\tLDX\t\t#RES\n\t\tLDA\t\t#$EE\nFILL\tSTA\t\t,X+\n\t\tCMPX\t#RES+%d\n\t\tBNE\t\tFILL\n' % N
    b += '\t\tLDA\t\t#15\n\t\tSTA\t\t>FUSE\n\t\tLDA\t\t#$81\n\t\tSTA\t\t>RING\n\t\tJMP\t\t>$00001000\n'
    b += ('\t\tORG\t\t$FFFF3000\n\t\tLDX\t\t#$11223344\n\t\tLDY\t\t#$55667788\n\t\tLDU\t\t#$99AABBCC\n\t\tLDS\t\t#$%08X\n'
          '\t\t%s\nEND1\tBRA\t\tEND1\n' % (s, last))
    for i, (label, at) in enumerate((('SWH', 0x8000), ('TRH', 0x8100))):
        b += '\t\tORG\t\t$FFFF%04X\n%s\t\tLDA\t\t#$5A\n\t\tSTA\t\t>RES+%d\nE%d\t\tBRA\t\tE%d\n' % (at, label, i, i, i)
    # NMI : ring, S, the old S above the frame, the 64 bytes under the top of the rescue stack
    b += ('\t\tORG\t\t$FFFF8200\nNMH\t\tSTS\t\t>RES+4\n\t\tLDA\t\t>RING\n\t\tSTA\t\t>RES+3\n\t\tLDQ\t\t>$%08X\n\t\tSTQ\t\t>RES+8\n'
          '\t\tLDX\t\t#$%08X\n\t\tLDY\t\t#RES+16\nCOPY\tLDA\t\t,X+\n\t\tSTA\t\t,Y+\n\t\tCMPX\t#$%08X\n\t\tBNE\t\tCOPY\n'
          '\t\tLDA\t\t#$5A\n\t\tSTA\t\t>RES+2\nE2\t\tBRA\t\tE2\n' % (TOP - 4, TOP - 64, TOP))
    return b + M.EQUS + '\t\tORG\t\t$FFFFFFBC\n\t\tFDB\t\t$%04X,$%04X\n' % (rescue >> 16, rescue & 0xFFFF) + M.vect_with(
        {0x1d: '$8000', 0x18: '$8100', 0x1e: '$8200'})


def run(asm):
    tmp, elf = M.build(asm)
    if tmp is None:
        sys.exit(elf)
    if RTL:
        r = subprocess.run([os.environ['SOC63F09'], '--ncpus', '1', '--elf', elf, '--ticks', '20000000', '--peek',
                            '0x%X:%d' % (M.RESULT, N)], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=900)
        out = []
        for line in (r.stdout + r.stderr).splitlines():
            p = line.split(':', 1)
            if len(p) == 2 and len(p[0]) in (9, 10) and p[0].startswith('FFFF'):
                out += [int(t, 16) if t != '--' else -1 for t in p[1].split()]
        return out[:N]
    res = os.path.join(tmp, 'res.bin')
    open(os.path.join(tmp, 's.ini'), 'w').write('load %s\nreset\nstep 4000\ndump %s %X-%X\nquit\n' % (elf, res, M.RESULT, M.RESULT + N - 1))
    subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, stdin=subprocess.DEVNULL, timeout=60)
    return list(open(res, 'rb').read())


count = bad = 0


def check(name, ok, got=None):
    global count, bad
    count += 1
    if not ok:
        bad += 1
    print('%-70s %s' % (name, 'OK' if ok else 'FAIL %s' % (bytes(x & 255 for x in got).hex(' ') if got else '')))


def word(v, at):
    return int.from_bytes(bytes(x & 255 for x in v[at:at + 4]), 'big')


r = run(prog(0x1000, 'SWI'))
check('mapped stack : the SWI handler only', r[:3] == [0x5A, 0xEE, 0xEE], r)
for what, last in (('SWI', 'SWI'), ('PSHS', 'PSHS\tX,Y')):
    r = run(prog(0x9000, last))
    frame = bytes(x & 255 for x in r[16:16 + 64])
    s = word(r, 4)
    used = TOP - 4 - s
    check('%s, S not mapped : NMI handler only' % what, r[:3] == [0xEE, 0xEE, 0x5A], r)
    check('%s : handler in ring 0, MMU on' % what, r[3] & 0x83 == 0x80, r)
    check('%s : old S above the frame' % what, word(r, 8) == 0x9000, r)
    check('%s : frame under it, on the rescue stack' % what, 20 < used < 60, r)
    f = frame[64 - 4 - used:60] if 20 < used < 60 else b''
    check('%s : X, Y, U of the program in the frame' % what,
          all(bytes.fromhex(v) in f for v in ('11223344', '55667788', '99aabbcc')), r)
    check('%s : PC of the frame on the faulting instruction' % what, f[-4:] == (0x1016).to_bytes(4, 'big'), r)
# the rescue stack needs no mapping in the faulting ring : the read of its address is a vector fetch, the MMU is in
# ring 0 from there on
own = prog(0x9000, 'SWI', rescue=0xFFFC3E00).replace(
    '\t\tLDA\t\t#15\n', M.mapping(0, 0xFFFC3000, 0xFFFFC3, AM | W | R) + '\t\tLDA\t\t#15\n', 1)
r = run(own)
check('rescue stack mapped in ring 0 only : NMI handler', r[:3] == [0xEE, 0xEE, 0x5A], r)
r = run(prog(0x9000, 'SWI', rescue=0x00009000))
check('rescue stack not mapped either : reset, no handler', r[:3] == [0xEE, 0xEE, 0xEE], r)


def faults(handlers):
    # page faults one after the other, no RTI : each handler reloads S and goes on.  handlers : the vectors mapped
    b = M.PRELUDE + M.common_maps([0]) + M.mapping(0, 0xFFFF8000, 0xFFFFF8, AM | X | R)
    b += '\t\tCLR\t\t>RES\n\t\tCLR\t\t>RES+1\n\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n'
    b += 'NEXT\t\tLDA\t\t>$00009000\nE0\t\tBRA\t\tE0\n'
    b += ('\t\tORG\t\t$FFFF8100\nTRH\t\tLDS\t\t#$FFFD0000\n\t\tINC\t\t>RES\n\t\tLDA\t\t>RES\n\t\tCMPA\t#5\n'
          '\t\tLBNE\tNEXT\nE1\t\tBRA\t\tE1\n')
    b += '\t\tORG\t\t$FFFF8200\nNMH\t\tINC\t\t>RES+1\nE2\t\tBRA\t\tE2\n'
    return b + M.EQUS + M.vect_with(handlers)


r = run(faults({0x18: '$8100', 0x1e: '$8200'}))
check('5 page faults, no RTI : 5 TRAP, no NMI', r[:2] == [5, 0], r)
r = run(faults({0x18: '$9100', 0x1e: '$8200'}))
check('TRAP handler not mapped : NMI', r[:2] == [0, 1], r)
r = run(faults({0x18: '$9100', 0x1e: '$9200'}))
check('TRAP and NMI handlers not mapped : reset', r[:2] == [0, 0], r)
print('%d checks, %d failed' % (count, bad))
sys.exit(1 if bad else 0)
