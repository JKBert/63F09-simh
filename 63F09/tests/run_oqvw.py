#!/usr/bin/env python3
"""run_oqvw.py [-v] [arith|autoinc|stack ...] : O/V/Q/W arithmetic, ,R+/,R++/,-R/,--R steps and PSH/PUL lists with DS/V/E/F,
on soc63f09 (the RTL) and on this simulator.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

Same principle as run_wide.py: every case sets a known state, runs ONE instruction, then writes its registers, CC and a memory
window in a slot at RES = $FFFC0400 + STRIDE * case.  The two result areas are compared case by case.  The reference emulator
is $SOC63F09 (default: the emulator of the 63F09-emulator tree).

  arith    : LD/ST/ADD/ADC/SUB/SBC/AND/OR/EOR/BIT/CMP on W, Q, V, O (immediate, direct, indexed, extended) and
             CLR/COM/DEC/INC/NEG/TST/ASL/ASR/LSL/LSR/ROL/ROR on W, Q, V, O, plus SEXW
  autoinc  : loads and stores of 1, 2, 4 and 8 bytes with ,R+ ,R++ ,-R ,--R (X, Y, U) and the indirect [,R++] [,--R]
  stack    : PSHS/PSHU/PULS/PULU with lists containing DS, V, E, F, W, Q, O
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
A09 = os.path.expanduser('~/cvs/gcc/binutils-gdb/test/a09_reference/a09')
EMU = os.environ.get('SOC63F09', os.path.expanduser('~/cvs/gcc/github/63F09-emulator/build/soc63f09'))
CONV = os.path.join(HERE, '..', 'tools', 's09_to_elf.py')
RES = 0xFFFFC0400
verbose = '-v' in sys.argv
groups = [a for a in sys.argv[1:] if not a.startswith('-')] or ['arith', 'autoinc', 'stack']

PROLOGUE = ['\t\tORG\t\t$FFFF0010', '\t\tLDMD\t#$31', '\t\tLDS\t\t#$FFFD0000', '\t\tLDD\t\t#$FFFC', '\t\tTFR\t\tD,DS',
            '\t\tLDA\t\t#$03', '\t\tTFR\t\tA,DP']
EPILOGUE = ['END:', '\t\tBRA\t\tEND', '', 'RES\t\tEQU\t\t$FFFC0400', '', '\t\tORG\t\t$FFFFFFF0'] + \
           ['\t\tFDB\t\t$0000'] * 7 + ['\t\tFDB\t\t$0010', '', '\t\tEND']


def fill(base, length, seed):
    """Store a known pattern of `length` bytes (multiple of 4) at the address `base`, with extended LDQ/STQ."""
    L = []
    for k in range(0, length, 4):
        w = 0
        for i in range(4):
            w = (w << 8) | (((k + i) * 0x3B + seed) & 0xFF)
        L += ['\t\tLDQ\t\t#$%08X' % w, '\t\tSTQ\t\t>$%08X' % (base + k)]
    return L


def copy(src, length, dst):
    """Copy `length` bytes (multiple of 4) from `src` to the expression `dst` (a label + offset)."""
    L = []
    for k in range(0, length, 4):
        L += ['\t\tLDQ\t\t>$%08X' % (src + k), '\t\tSTQ\t\t>%s+%d' % (dst, k)]
    return L


def save_regs(base):
    """Registers after the instruction: D W V X Y U S DS (28 bytes), CC (+28), DP (+29), 0 (+30).  PSHS CC first: stores change the flags."""
    return ['\t\tPSHS\tCC', '\t\tSTD\t\t>%s' % base, '\t\tSTW\t\t>%s+2' % base, '\t\tSTV\t\t>%s+4' % base,
            '\t\tSTX\t\t>%s+8' % base, '\t\tSTY\t\t>%s+12' % base, '\t\tSTU\t\t>%s+16' % base,
            '\t\tLEAX\t1,S', '\t\tSTX\t\t>%s+20' % base, '\t\tSTDS\t>%s+24' % base,
            '\t\tLDA\t\t,S+', '\t\tSTA\t\t>%s+28' % base, '\t\tTFR\t\tDP,A', '\t\tSTA\t\t>%s+29' % base,
            '\t\tLDD\t\t#$0000', '\t\tSTD\t\t>%s+30' % base]


# ---------------------------------------------------------------------------------------------------------------------- arith
SIZE = {'w': 2, 'q': 4, 'v': 4, 'o': 8}
PAIRS = {2: [(0x7FFF, 0x0001), (0x8000, 0xFFFF), (0x0000, 0x0000), (0xA55A, 0x5AA5), (0xFFFF, 0x0001)],
         4: [(0x7FFFFFFF, 0x00000001), (0x80000000, 0xFFFFFFFF), (0, 0), (0xA55A3CC3, 0x5AA5C33C), (0xFFFFFFFF, 0x00000001)],
         8: [(0x7FFFFFFFFFFFFFFF, 1), (0x8000000000000000, 0xFFFFFFFFFFFFFFFF), (0, 0),
             (0xA55A3CC30F1E2D3C, 0x5AA5C33CF0E1D2C3), (0xFFFFFFFFFFFFFFFF, 1)]}
UNVAL = {2: [0, 1, 0x7FFF, 0x8000, 0xFFFF, 0xA55A], 4: [0, 1, 0x7FFFFFFF, 0x80000000, 0xFFFFFFFF, 0xA55A3CC3],
         8: [0, 1, 0x7FFFFFFFFFFFFFFF, 0x8000000000000000, 0xFFFFFFFFFFFFFFFF, 0xA55A3CC30F1E2D3C]}
BIN = ['ld', 'add', 'adc', 'sub', 'sbc', 'and', 'or', 'eor', 'bit', 'cmp', 'st']
UN = ['clr', 'com', 'dec', 'inc', 'neg', 'tst', 'asl', 'asr', 'lsl', 'lsr', 'rol', 'ror']
FORMS = ['#', '<$08', '8,x', '>$FFFC0308']
OPADDR = 0xFFFFC0308


def regs_for(r, val):
    """(D, W, V) that put `val` in the register r, the others at known values."""
    D, W, V = 0x1357, 0x9BDF, 0x2468ACE0
    if r == 'w':
        W = val
    elif r == 'q':
        D, W = val >> 16, val & 0xFFFF
    elif r == 'v':
        V = val
    else:
        D, W, V = val >> 48, (val >> 32) & 0xFFFF, val & 0xFFFFFFFF
    return D, W, V


def arith_cases():
    C = []
    for r in 'wqvo':
        sz = SIZE[r]
        for m in BIN:
            for f in FORMS:
                if m == 'st' and f == '#':
                    continue
                pairs = PAIRS[sz] if f == '8,x' else PAIRS[sz][:2]
                for rv, opd in pairs:
                    for cc in (0x00, 0x0F):
                        C.append(('%s%s' % (m, r), f, sz, rv, opd, cc))
        for m in UN:
            for v in UNVAL[sz]:
                for cc in (0x00, 0x0F):
                    C.append(('%s%s' % (m, r), '', sz, v, 0, cc))
    for v in UNVAL[2]:
        for cc in (0x00, 0x0F):
            C.append(('sexw', '', 2, v, 0, cc))
    return C


def arith_build(sub, stride):
    L = list(PROLOGUE)
    for n, (mn, f, sz, rv, opd, cc) in enumerate(sub):
        r = 'w' if mn == 'sexw' else mn[-1]
        D, W, V = regs_for(r, rv)
        L.append('* case %d : %s %s reg=%X opd=%X cc=%02X' % (n, mn, f, rv, opd, cc))
        L += fill(OPADDR, 16, n & 0xFF)
        op = '%0*X' % (sz * 2, opd)
        if f:                                            # the operand, big-endian, at $FFFC0308
            for k in range(0, sz, 4) if sz >= 4 else []:
                L += ['\t\tLDQ\t\t#$%s' % op[2 * k:2 * k + 8], '\t\tSTQ\t\t>$%08X' % (OPADDR + k)]
            if sz == 2:
                L += ['\t\tLDD\t\t#$%s' % op, '\t\tSTD\t\t>$%08X' % OPADDR]
        L += ['\t\tLDX\t\t#$FFFC0300', '\t\tLDY\t\t#$FFFC0320', '\t\tLDU\t\t#$FFFC0360',
              '\t\tLDD\t\t#$%04X' % D, '\t\tLDW\t\t#$%04X' % W, '\t\tLDV\t\t#$%08X' % V,
              '\t\tANDCC\t#$00', '\t\tORCC\t#$%02X' % cc]
        L.append('\t\t%s\t%s' % (mn, ('#$' + op) if f == '#' else f))
        base = 'RES+%d' % (stride * n)
        L += save_regs(base) + copy(OPADDR, 16, base + '+32')
    return L + EPILOGUE


# ---------------------------------------------------------------------------------------------------------------------- autoinc
WIN = 0xFFFFC0300          # 64-byte window, the pointer starts in its middle
MID = WIN + 0x20
PTR = WIN + 0x30           # the indirect forms read a 4-byte pointer that points here
WIDTH = {'a': 1, 'd': 2, 'w': 2, 'q': 4, 'o': 8}


def autoinc_cases():
    C = []
    for op in ('ld', 'st'):
        for w in 'adwqo':
            for rr in 'xyu':
                for f in (',%s+', ',%s++', ',-%s', ',--%s', '[,%s++]', '[,--%s]'):
                    C.append((op + w, f % rr, rr))
    return C


def autoinc_build(sub, stride):
    L = list(PROLOGUE)
    for n, (mn, f, rr) in enumerate(sub):
        L.append('* case %d : %s %s' % (n, mn, f))
        L += fill(WIN, 64, (n * 7) & 0xFF)
        if f.startswith('['):                            # pointer at MID (for ++) or MID-4 (for --) to PTR
            L += ['\t\tLDQ\t\t#$%08X' % (PTR & 0xFFFFFFFF), '\t\tSTQ\t\t>$%08X' % (MID if '++' in f else MID - 4)]
        L += ['\t\tLDX\t\t#$FFFC0340', '\t\tLDY\t\t#$FFFC0350', '\t\tLDU\t\t#$FFFC0360',
              '\t\tLD%s\t\t#$%08X' % (rr.upper(), MID & 0xFFFFFFFF),
              '\t\tLDD\t\t#$A1B2', '\t\tLDW\t\t#$C3D4', '\t\tLDV\t\t#$E5F60718', '\t\tANDCC\t#$00', '\t\tORCC\t#$0A']
        L.append('\t\t%s\t%s' % (mn, f))
        base = 'RES+%d' % (stride * n)
        L += save_regs(base) + copy(WIN, 64, base + '+32')
    return L + EPILOGUE


# ---------------------------------------------------------------------------------------------------------------------- stack
SWIN = 0xFFFFC0380         # 64-byte window, the stack pointer starts in its middle
LISTS = ['DS', 'V', 'E', 'F', 'E,F', 'W', 'Q', 'O', 'DS,V', 'D,DS', 'V,X', 'B,E', 'A,F', 'DP,E,V',
         'CC,A,B,DP,X,Y,DS,V,E,F', 'CC,D,W,V,DS,X,Y,DP']


def stack_cases():
    C = []
    for op in ('pshs', 'pshu', 'puls', 'pulu'):
        for lst in LISTS:
            # the other stack pointer only in pushes: a pulled S or U would hold a pattern, not an address
            other = 'U' if op == 'pshs' else 'S'
            full = lst.replace(',Y,', ',Y,%s,' % other) if op.startswith('psh') and 'Y,' in lst else lst
            C.append((op, full))
    return C


def stack_build(sub, stride):
    L = list(PROLOGUE)
    for n, (op, lst) in enumerate(sub):
        L.append('* case %d : %s %s' % (n, op, lst))
        L += fill(SWIN, 64, (n * 13 + 5) & 0xFF)
        sp = (SWIN + 0x20) & 0xFFFFFFFF
        L += ['\t\tLDX\t\t#$11223344', '\t\tLDY\t\t#$55667788', '\t\tLDU\t\t#$FFFC0360',
              '\t\tLDD\t\t#$1234', '\t\tTFR\t\tD,DS', '\t\tLDA\t\t#$5A', '\t\tTFR\t\tA,DP',
              '\t\tLDD\t\t#$A1B2', '\t\tLDW\t\t#$C3D4', '\t\tLDV\t\t#$E5F60718']
        if op.endswith('u'):
            L += ['\t\tLDU\t\t#$%08X' % sp]
        else:
            L += ['\t\tLEAS\t\t-16,S', '\t\tSTS\t\t>$FFFC03F0', '\t\tLDS\t\t#$%08X' % sp]
        L += ['\t\tANDCC\t#$00', '\t\tORCC\t#$2A', '\t\t%s\t%s' % (op.upper(), lst)]
        base = 'RES+%d' % (stride * n)
        L += save_regs(base) + copy(SWIN, 64, base + '+32')
        if not op.endswith('u'):
            L += ['\t\tLDS\t\t>$FFFC03F0', '\t\tLEAS\t\t16,S']
        L += ['\t\tLDD\t\t#$FFFC', '\t\tTFR\t\tD,DS', '\t\tLDA\t\t#$03', '\t\tTFR\t\tA,DP']
    return L + EPILOGUE


# ---------------------------------------------------------------------------------------------------------------------- runner
GROUPS = {'arith': (arith_cases, arith_build, 64, 48, 120),
          'autoinc': (autoinc_cases, autoinc_build, 128, 96, 60),
          'stack': (stack_cases, stack_build, 128, 96, 64)}


def sh(cmd, timeout=300, **kw):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=timeout, **kw)
    except subprocess.TimeoutExpired:
        return subprocess.CompletedProcess(cmd, 124, '', 'TIMEOUT')


def label(c):
    return ' '.join(('%X' % x) if isinstance(x, int) else str(x) for x in c)


tot = bad = 0
for g in groups:
    mk, build, stride, cmp, part = GROUPS[g]
    cases = mk()
    for p in range((len(cases) + part - 1) // part):
        sub = cases[p * part:(p + 1) * part]
        tmp = tempfile.mkdtemp()
        open(os.path.join(tmp, 't.asm'), 'w').write('\n'.join(build(sub, stride)) + '\n')
        ra = sh([A09, '-oF09', '-S', 't.asm'], cwd=tmp)
        if not os.path.exists(os.path.join(tmp, 't.s09')):
            print('%s part %d: a09 failed %s' % (g, p + 1, (ra.stdout + ra.stderr)[-300:]))
            bad += len(sub); tot += len(sub); continue
        elf = os.path.join(tmp, 'p.elf')
        sh(['python3', CONV, os.path.join(tmp, 't.s09'), elf])
        size = stride * len(sub)
        r = sh([EMU, '--ncpus', '1', '--elf', elf, '--ticks', str(6000000 * len(sub) + 20000000),
                '--peek', '0x%X:%d' % (RES, size)], timeout=1800)
        ref = bytearray()
        for line in r.stdout.splitlines() + r.stderr.splitlines():
            m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F-]{2} ?)+)', line)
            if m and int(m.group(1), 16) >= RES:
                ref += bytes(0 if t == '--' else int(t, 16) for t in m.group(2).split())
        ref = bytes(ref[:size])
        out = os.path.join(tmp, 'sim.bin')
        open(os.path.join(tmp, 's.ini'), 'w').write('load %s\nboot cpu\ngo\ndump %s %x-%x\n' % (elf, out, RES, RES + size - 1))
        rs = sh([SIM, os.path.join(tmp, 's.ini')], timeout=120)
        got = open(out, 'rb').read() if os.path.exists(out) else b''
        stop = [l for l in rs.stdout.splitlines() if 'Not implemented' in l or 'Nonexistent' in l or 'Branch to self' in l]
        if len(ref) != size or len(got) != size or not any(ref) or not any(got):
            print('%s part %d RUN FAILED: reference %d bytes (%s), simulator %d bytes (%s) %s'
                  % (g, p + 1, len(ref), 'nz' if any(ref) else 'zero', len(got), 'nz' if any(got) else 'zero', stop[:1]))
            bad += len(sub); tot += len(sub); continue
        nb = 0
        for k, c in enumerate(sub):
            a, b = ref[stride * k:stride * k + cmp], got[stride * k:stride * k + cmp]
            tot += 1
            if a != b:
                nb += 1; bad += 1
                if verbose:
                    d = [i for i in range(cmp) if a[i] != b[i]]
                    print('  %s : bytes %s\n      ref %s\n      sim %s' % (label(c), d[:12], a.hex(), b.hex()))
        print('%s part %d: %d cases, %d differ  %s' % (g, p + 1, len(sub), nb, stop[0][:80] if stop else ''))
print('%d cases, %d differ' % (tot, bad))
sys.exit(1 if bad else 0)
