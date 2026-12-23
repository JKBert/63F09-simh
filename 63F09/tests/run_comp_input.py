#!/usr/bin/env python3
"""run_comp_input.py [-v] : the keyboard and the mouse of the graphics window of the companion reach the PS/2 63F20 of the SoC.
The simulator opens its window on a virtual X server (Xvfb), xdotool types and moves the mouse in it, a program of the SoC keeps
the bytes it receives.  Skipped without Xvfb and xdotool.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude
"""
import os, shutil, subprocess, sys, time, types

HERE = os.path.dirname(os.path.abspath(__file__))
argv, sys.argv = sys.argv, [sys.argv[0]]
M = types.ModuleType('run_mmu')         # the helpers of run_mmu.py, without its cases
M.__file__ = os.path.join(HERE, 'run_mmu.py')
exec(open(M.__file__).read().split('\nbad = 0\n')[0], M.__dict__)
sys.argv = argv
AM, W, R = M.AM, M.W, M.R

if not shutil.which('Xvfb') or not shutil.which('xdotool'):
    print('skipped : no Xvfb or xdotool')
    sys.exit(0)

def program():
    body = M.PRELUDE
    body += M.mapping(0, 0xFFFF1000, 0xFFFFF1, AM | M.X | R) + M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)
    body += M.mapping(0, 0xFFFE2000, 0xFFFFE2, AM | W | R)      # PS/2
    body += M.mapping(0, 0xFFFC1000, 0xE00008, AM | W | R)      # slot 1
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'
    for n, v in ((4, 320), (5, 8), (6, 8), (7, 8), (8, 200), (9, 2), (10, 2), (11, 4), (0, 1)):
        body += '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>GFX+%d\n' % (v.to_bytes(4, 'little').hex().upper(), 8 * n)
    body += ('\t\tLDA\t\t#$01\n\t\tSTA\t\t>PS2\n\t\tSTA\t\t>PS2+4\n\t\tLDA\t\t#$F4\n\t\tSTA\t\t>PS2+5\n'
             'ACK\t\tLDA\t\t>PS2+4\n\t\tBITA\t#$01\n\t\tBEQ\t\tACK\n\t\tLDA\t\t>PS2+5\n'
             '\t\tLDX\t\t#$%08X\n\t\tLDY\t\t#$%08X\n\t\tCLR\t\t>LAST\n' % (RESK, RESM) +
             'LOOP\t\tLDA\t\t>PS2+4\n\t\tBITA\t#$01\n\t\tBEQ\t\tNOMS\n\t\tLDA\t\t>PS2+5\n\t\tSTA\t\t,Y+\n'
             'NOMS\t\tLDA\t\t>PS2\n\t\tBITA\t#$01\n\t\tBEQ\t\tLOOP\n\t\tLDA\t\t>PS2+1\n\t\tSTA\t\t,X+\n'
             '\t\tLDB\t\t>LAST\n\t\tSTA\t\t>LAST\n\t\tCMPB\t#$F0\n\t\tBNE\t\tLOOP\n\t\tCMPA\t#$76\n\t\tBNE\t\tLOOP\n'      # Esc released
             'END\t\tBRA\t\tEND\n')
    equ = ('LCTRL\tEQU\t$FFFE1021\nGFX\tEQU\t$FFFC1000\nPS2\tEQU\t$FFFE2000\nLAST\tEQU\t$FFFC01F0\n')
    return body + M.EQUS + equ + M.VECT


RESK, RESM = 0xFFFC0100, 0xFFFC0180    # keyboard and mouse bytes, in the page of the results
tmp, elf = M.build(program())
if tmp is None:
    sys.exit(elf)

n = next(n for n in range(90, 140) if not os.path.exists('/tmp/.X11-unix/X%d' % n))
env = dict(os.environ, DISPLAY=':%d' % n, SDL_VIDEODRIVER='x11')
env.pop('WAYLAND_DISPLAY', None)
x = subprocess.Popen(['Xvfb', ':%d' % n, '-screen', '0', '1024x768x24', '-nolisten', 'tcp'], stderr=subprocess.DEVNULL)
sim = None


def xdo(*a):
    return subprocess.run(['xdotool'] + list(a), env=env, capture_output=True, text=True).stdout


try:
    time.sleep(1.0)
    res = os.path.join(tmp, 'res.bin')
    open(os.path.join(tmp, 's.ini'), 'w').write(
        'set cpu extbase=F00000000\nset cpu extmem=1\nset mmu legacy\nset comp enable\nload %s\nreset\ngo\n'
        'dump %s FFFFC0100-FFFFC01FF\nquit\n' % (elf, res))
    sim = subprocess.Popen([M.SIM, os.path.join(tmp, 's.ini')], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, text=True, env=env)
    for i in range(100):
        win = xdo('search', '--name', '63F45').split()
        if win or sim.poll() is not None:
            break
        time.sleep(0.1)
    if not win:
        sys.exit('FAIL : no window')
    time.sleep(1.0)
    xdo('mousemove', '--window', win[0], '160', '100')     # the pointer in the window
    xdo('windowfocus', win[0])
    xdo('click', '1')                   # takes the mouse (released by Ctrl-Right-Shift)
    time.sleep(0.5)
    xdo('mousemove_relative', '10', '6')
    time.sleep(0.5)
    xdo('mousedown', '3')
    time.sleep(0.3)
    xdo('mouseup', '3')
    time.sleep(0.3)
    for keys in (('key', 'a'), ('keydown', 'Shift_L'), ('key', 'b'), ('keyup', 'Shift_L'), ('key', 'Up'), ('key', 'Escape')):
        xdo(*keys)
        time.sleep(0.3)
    out = sim.communicate(timeout=60)[0]
except subprocess.TimeoutExpired:
    out = 'FAIL : the program did not end'
finally:
    if sim is not None and sim.poll() is None:
        sim.kill()
    x.terminate()
    x.wait()

got = open(res, 'rb').read() if os.path.exists(res) else bytes(256)
kb, ms = got[0:0x80].rstrip(b'\0'), got[0x80:0xF0]
if '-v' in sys.argv:
    print(out, tmp, kb.hex(), ms[:48].hex())
bad = 0


def check(label, ok, more):
    global bad
    print('%-28s %s %s' % (label, 'OK' if ok else 'FAIL', '' if ok else more))
    bad += not ok


want = bytes.fromhex('1cf01c' '12' '32f032' 'f012' 'e075e0f075' '76f076')
check('keys', kb == want, '%s, expected %s' % (kb.hex(), want.hex()))
pk = [ms[i:i + 3] for i in range(0, len(ms) - 2, 3) if ms[i] & 0x08]
dx = sum(p[1] - (256 if p[0] & 0x10 else 0) for p in pk)
dy = sum(p[2] - (256 if p[0] & 0x20 else 0) for p in pk)
states = [p[0] & 7 for p in pk]
check('mouse movement', (dx, dy) == (10, -6), '%d,%d, expected 10,-6 : %s' % (dx, dy, ms[:48].hex()))
check('mouse right button', 2 in states and states[-1:] == [0], 'buttons %s' % states)
sys.exit(1 if bad else 0)
