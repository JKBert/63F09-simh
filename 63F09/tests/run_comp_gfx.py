#!/usr/bin/env python3
"""run_comp_gfx.py [-v] [seed] : the graphics controller 63F45 of the companion (m63f09_gfx.c) : registers, frame memory written by
the processor, 2D engine (FILL, COPY with overlap, MONO, raster operations) against a model, picture of the SDL2 window
(SCREENSHOT, driver dummy), vertical blanking.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude
"""
import os, random, struct, subprocess, sys, tempfile, types, zlib

HERE = os.path.dirname(os.path.abspath(__file__))
argv, sys.argv = sys.argv, [sys.argv[0]]
M = types.ModuleType('run_mmu')         # the helpers of run_mmu.py (assembler, mapping of the pages), without its cases
M.__file__ = os.path.join(HERE, 'run_mmu.py')
exec(open(M.__file__).read().split('\nbad = 0\n')[0], M.__dict__)
sys.argv = argv
AM, W, R = M.AM, M.W, M.R

WIDTH, HEIGHT, PITCH = 64, 32, 32       # pixels, lines, beats
ROWS = 40                               # rows of the memory : the last 8 hold the bitmaps
SIZE = ROWS * PITCH * 6


def addr(x, y):
    return y * PITCH * 6 + x * 3


def model(fb, op, rop, transp, dx, dy, w, h, sx, sy, fg, bg):
    old = bytes(fb)                     # rectangles of one engine call may overlap : as memmove
    for y in range(h):
        for x in range(w):
            if op == 2:
                src = old[addr(sx + x, sy + y):addr(sx + x, sy + y) + 3]
            elif op == 3:
                bit = sx + x
                src = struct.pack('<I', fg)[:3]
                if not old[addr(0, sy + y) + bit // 8] & (0x80 >> (bit & 7)):
                    if transp:
                        continue
                    src = struct.pack('<I', bg)[:3]
            else:
                src = struct.pack('<I', fg)[:3]
            a = addr(dx + x, dy + y)
            for j in range(3):
                s, d, r = src[j], fb[a + j], 0
                for bit in range(8):
                    r |= ((rop >> (2 * ((s >> bit) & 1) + ((d >> bit) & 1))) & 1) << bit
                fb[a + j] = r


def program(seed):
    rnd = random.Random(seed)
    body = M.PRELUDE + M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)
    body += M.mapping(0, 0xFFFC1000, 0xE00008, AM | W | R)      # slot 1
    body += M.mapping(0, 0xFFFC3000, 0xD00000, AM | W | R)      # frame memory
    body += M.mapping(0, 0xFFFC4000, 0xD00001, AM | W | R)
    for k in range(1, 8):               # the program is longer than a page
        body += M.mapping(0, 0xFFFF0000 + k * 0x1000, 0xFFFFF0 + k, AM | M.X | R)
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'

    def reg(n, v):
        return '\t\tLDQ\t\t#$%08X\n\t\tSTQ\t\t>GFX+%d\n' % (v, 8 * n)

    fb = bytearray(SIZE)
    for y in range(ROWS):               # a random picture, written by the processor
        for k in range(0, PITCH * 6, 24):
            v = rnd.getrandbits(32)
            a = y * PITCH * 6 + k
            fb[a:a + 4] = v.to_bytes(4, 'big')
            body += '\t\tLDQ\t\t#$%08X\n\t\tSTQ\t\t>FB+%d\n' % (v, a)
    body += reg(3, PITCH) + reg(17, 0) + reg(18, PITCH) + reg(21, 0) + reg(22, PITCH)
    for i in range(60):
        op = rnd.choice((1, 2, 2, 3))
        rop = rnd.choice((0xC, 0xC, 0x6, 0x8, 0xE, 0x5, 0x0, 0xF))
        transp = rnd.randrange(2)
        w, h = rnd.randrange(1, 40), rnd.randrange(1, 12)
        dx, dy = rnd.randrange(WIDTH - w + 1), rnd.randrange(HEIGHT - h + 1)
        if op == 3:
            sx, sy = rnd.randrange(PITCH * 48 - w), rnd.randrange(HEIGHT, ROWS - 0) if h == 1 else HEIGHT
            h = min(h, ROWS - sy)
        elif i % 3 == 0:                # overlap
            sx = max(0, min(WIDTH - w, dx + rnd.randrange(-3, 4)))
            sy = max(0, min(HEIGHT - h, dy + rnd.randrange(-2, 3)))
        else:
            sx, sy = rnd.randrange(WIDTH - w + 1), rnd.randrange(HEIGHT - h + 1)
        fg, bg = rnd.getrandbits(24), rnd.getrandbits(24)
        model(fb, op, rop, transp, dx, dy, w, h, sx, sy, fg, bg)
        body += (reg(19, dx | dy << 16) + reg(20, w | h << 16) + reg(23, sx | sy << 16) + reg(24, fg) + reg(25, bg)
                 + reg(16, op | rop << 2 | transp << 6 | 0x100))
    for n, v in zip(range(4, 12), (WIDTH, 8, 8, 8, HEIGHT, 2, 2, 4)):
        body += reg(n, v)
    body += reg(2, 0) + reg(0, 1)
    body += ('WAIT\t\tLDA\t\t>GFX+99\n\t\tCMPA\t#3\n\t\tBLO\t\tWAIT\n'          # 3 frames
             '\t\tLDQ\t\t>GFX+120\n\t\tSTQ\t\t>RES\n\t\tLDQ\t\t>GFX+8\n\t\tSTQ\t\t>RES+4\n'
             '\t\tLDQ\t\t>GFX+208\n\t\tSTQ\t\t>RES+8\n')
    # a pixel written after the last frame drawn, then the program stops at once : the stop must show it
    for a in range(addr(1, 1), addr(2, 1)):
        fb[a] ^= 0xFF
        body += '\t\tLDA\t\t#$%02X\n\t\tSTA\t\t>FB+%d\n' % (fb[a], a)
    body += 'END\t\tBRA\t\tEND\n'
    equ = 'LCTRL\tEQU\t$FFFE1021\nGFX\tEQU\t$FFFC1000\nFB\tEQU\t$FFFC3000\n'
    return body + M.EQUS + equ + M.VECT, fb


def png(path):
    d = open(path, 'rb').read()
    p, data, head = 8, b'', None
    while p < len(d):
        n, t = struct.unpack('>I4s', d[p:p + 8])
        if t == b'IHDR':
            head = struct.unpack('>IIBBBBB', d[p + 8:p + 21])
        if t == b'IDAT':
            data += d[p + 8:p + 8 + n]
        p += 12 + n
    w, h, depth, kind = head[:4]
    bpp = {2: 3, 6: 4}[kind]
    raw, out, prev = zlib.decompress(data), [], bytes(w * bpp)
    for y in range(h):
        f = raw[y * (w * bpp + 1)]
        line = bytearray(raw[y * (w * bpp + 1) + 1:(y + 1) * (w * bpp + 1)])
        for i in range(len(line)):
            a = line[i - bpp] if i >= bpp else 0
            b = prev[i]
            c = prev[i - bpp] if i >= bpp else 0
            if f == 4:
                pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                line[i] = (line[i] + (a if pa <= pb and pa <= pc else b if pb <= pc else c)) & 255
            else:
                line[i] = (line[i] + (0, a, b, (a + b) // 2)[f]) & 255
        prev = line
        out.append([tuple(line[x * bpp:x * bpp + 3]) for x in range(w)])
    return w, h, out


seed = int(([a for a in sys.argv[1:] if a.isdigit()] or ['1'])[0])
asm, fb = program(seed)
tmp, elf = M.build(asm)
if tmp is None:
    sys.exit(elf)
res, mem, shot = [os.path.join(tmp, n) for n in ('res.bin', 'fb.bin', 'shot')]
open(os.path.join(tmp, 's.ini'), 'w').write(
    'set cpu extbase=F00000000\nset cpu extmem=1\nset comp enable\nload %s\nreset\ngo\ndump %s %X-%X\n'
    'dump %s D00000000-D%08X\nscreenshot %s\nquit\n' % (elf, res, M.RESULT, M.RESULT + 11, mem, SIZE - 1, shot))
r = subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=300,
                   env=dict(os.environ, SDL_VIDEODRIVER='dummy'))
if '-v' in sys.argv:
    print(r.stdout, r.stderr, tmp)
bad = 0


def check(label, ok, more=''):
    global bad
    print('%-28s %s %s' % (label, 'OK' if ok else 'FAIL', '' if ok else more))
    bad += not ok


got = open(res, 'rb').read() if os.path.exists(res) else b''
check('ID, STATUS, E_STATUS', got[:4] == (0x63F45001).to_bytes(4, 'big') and got[7:8] != b'' and (got[7] & 0x0C) == 0x0C
      and got[11:12] == b'\x02', got.hex())
got = open(mem, 'rb').read() if os.path.exists(mem) else b''
diff = [i for i in range(SIZE) if i >= len(got) or got[i] != fb[i]]
check('frame memory after 60 ops', not diff, '%d bytes differ, first at %s' % (len(diff), diff[:1]))
shots = [f for f in os.listdir(tmp) if f.startswith('shot')]
if not shots:
    check('picture', False, 'no screenshot : ' + r.stdout[-300:])
else:
    w, h, pix = png(os.path.join(tmp, shots[0])) if shots[0].endswith('png') else (0, 0, [])
    wrong = sum(1 for y in range(h) for x in range(w) if pix[y][x] != (fb[addr(x, y) + 2], fb[addr(x, y) + 1], fb[addr(x, y)]))
    check('picture %dx%d' % (w, h), (w, h) == (WIDTH, HEIGHT) and not wrong, '%s : %d pixels differ' % (shots[0], wrong))


# SET GFX WINDOW and NOWINDOW, with no program : what a screenshot gives, and no wait without an end
def session(commands):
    open(os.path.join(tmp, 'w.ini'), 'w').write('set comp enable\n%squit\n' % commands)
    return subprocess.run([M.SIM, os.path.join(tmp, 'w.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL,
                          timeout=120, env=dict(os.environ, SDL_VIDEODRIVER='dummy'))


kept = os.path.join(tmp, 'kept')
r = session('set gfx window\nshow gfx\nreset\nscreenshot %s\n' % kept)
shots = [f for f in os.listdir(tmp) if f.startswith('kept')]
w, h = png(os.path.join(tmp, shots[0]))[:2] if shots and shots[0].endswith('png') else (640, 480)
check('window before any program', bool(shots) and (w, h) == (640, 480), r.stdout[-300:])
r = session('set gfx nowindow\nshow gfx\nscreenshot %s\n' % os.path.join(tmp, 'none'))
check('no window, no screenshot', not [f for f in os.listdir(tmp) if f.startswith('none')] and 'nowindow' in r.stdout
      and 'No video' in r.stdout, r.stdout[-300:])
sys.exit(1 if bad else 0)
