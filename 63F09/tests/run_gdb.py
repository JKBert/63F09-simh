#!/usr/bin/env python3
"""run_gdb.py [-v] : the gdb stub of the simulator (command GDB), driven by m6809-unknown-elf-gdb.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  gdb/carre.c  compiled -m63f09 -msoc -O0 -g : breakpoint on a function (after its prologue), its argument, the backtrace,
               finish (the int of 4 bytes returned in X), next, a global and a local variable, the thread of core 0.
               watch, rwatch, awatch of the global (stops after the instruction, old and new values).
  gdb/flottant.c  compiled -m63f09hf : finish of a float function (FP0, low 32 bits) and of a double one, $fp0.f, a write of
               $fp1 read back after a flush of the register cache of gdb.
  smp/lock.s   two cores : a breakpoint reached by core 1 (thread 2), stepi on that thread only (core 0 does not move), the
               write of a variable (set var), continue to the end.
"""
import os, re, socket, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
GDB = os.path.join(BIN, 'm6809-unknown-elf-gdb')
verbose = '-v' in sys.argv


def free_port():
    s = socket.socket()
    s.bind(('localhost', 0))
    p = s.getsockname()[1]
    s.close()
    return p


def session(tmp, elf, cmds, extra=''):
    port = free_port()
    ini = os.path.join(tmp, 's.ini')
    open(ini, 'w').write('%sload %s\nreset\ngdb %d\nquit\n' % (extra, elf, port))
    sim = subprocess.Popen([SIM, ini], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True)
    time.sleep(1)
    g = os.path.join(tmp, 'g.cmd')
    open(g, 'w').write('set pagination off\ntarget remote :%d\n%s\ndetach\n' % (port, cmds))
    r = subprocess.run([GDB, '-q', '-batch', '-x', g, elf], capture_output=True, text=True, timeout=120)
    try:
        sim.wait(timeout=30)
    except subprocess.TimeoutExpired:
        sim.kill()
    out = r.stdout + r.stderr
    if verbose:
        print(out)
    return out


bad = 0
tmp = tempfile.mkdtemp()

elf = os.path.join(tmp, 'carre.elf')
r = subprocess.run([os.path.join(BIN, 'm6809-unknown-elf-gcc'), '-m63f09', '-msoc', '-O0', '-g',
                    os.path.join(HERE, 'gdb', 'carre.c'), '-o', elf], capture_output=True, text=True)
if r.returncode:
    sys.exit('build failed: %s' % r.stderr)
out = session(tmp, elf, 'break carre\ncontinue\nbt\nprint n\nfinish\nnext\nprint total\nprint i\ninfo threads\ndelete\ncontinue')
checks = [r'Breakpoint 1, carre \(n=1\) at .*carre\.c', r'#1 .* in main \(\) at .*carre\.c', r'Value returned is \$2 = 2',
          r'\$3 = 2', r'\$4 = 1', r'Thread 1 \(core 0\)']
miss = [c for c in checks if not re.search(c, out)]
print('%-6s   %s' % ('carre', 'OK' if not miss else 'FAIL, missing : %s' % miss))
bad += 1 if miss else 0

out = session(tmp, elf, 'break main\ncontinue\ndelete\nwatch total\ncontinue\ncontinue\ndelete\nrwatch total\ncontinue\ndelete\n'
              'awatch total\ncontinue\ndelete\ncontinue')
checks = [r'Hardware watchpoint 2: total\s+Old value = 0\s+New value = 2', r'Old value = 2\s+New value = 7',
          r'Hardware read watchpoint 3: total\s+Value = 7', r'Hardware access \(read/write\) watchpoint 4: total\s+Old value = 7\s+New value = 17']
miss = [c for c in checks if not re.search(c, out)]
print('%-6s   %s' % ('watch', 'OK' if not miss else 'FAIL, missing : %s' % miss))
bad += 1 if miss else 0

elf = os.path.join(tmp, 'flottant.elf')
r = subprocess.run([os.path.join(BIN, 'm6809-unknown-elf-gcc'), '-m63f09hf', '-msoc', '-O0', '-g',
                    os.path.join(HERE, 'gdb', 'flottant.c'), '-o', elf], capture_output=True, text=True)
if r.returncode:
    sys.exit('build failed: %s' % r.stderr)
out = session(tmp, elf, 'break moitie\nbreak carre\ncontinue\nfinish\nprint $fp0.f\nprint/x $fp0.raw\ncontinue\nfinish\n'
              'set var $fp1.d = 6.5\nmaint flush register-cache\nprint $fp1.d\nnext\nprint gf\nprint gd\ndelete\ncontinue')
checks = [r'Breakpoint 1, moitie \(x=3\)', r'Value returned is \$1 = 1\.5', r'\$2 = 1\.5', r'\$3 = 0x3fc00000',
          r'Breakpoint 2, carre \(x=1\.5\)', r'Value returned is \$4 = 2\.25', r'\$5 = 6\.5', r'\$6 = 1\.5', r'\$7 = 2\.25']
miss = [c for c in checks if not re.search(c, out)]
print('%-6s   %s' % ('fpu', 'OK' if not miss else 'FAIL, missing : %s' % miss))
bad += 1 if miss else 0

elf = os.path.join(tmp, 'lock.elf')
for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', '-g', os.path.join(HERE, 'smp', 'lock.s'), '-o', elf + '.o'],
            [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', elf + '.o', '-o', elf]):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        sys.exit('build failed: %s' % r.stderr)
out = session(tmp, elf, 'break loop1\ncontinue\ninfo threads\nthread 1\ninfo registers pc\nthread 2\nstepi\nthread 1\n'
              'info registers pc\ndelete\nset var *(short*)0xfffc0100 = 0x1234\nx/2xb 0xfffc0100\ncontinue')
pcs = re.findall(r'^pc\s+(0x[0-9a-f]+)', out, re.M)
checks = [r'Thread 2 hit Breakpoint 1, 0xffff0062 in loop1', r'2\s+Thread 2 \(core 1\)', r'0xfffc0100:\s+0x12\s+0x34']
miss = [c for c in checks if not re.search(c, out)]
if len(pcs) != 2 or pcs[0] != pcs[1]:
    miss.append('core 0 moved during the stepi of core 1 (%s)' % pcs)
print('%-6s   %s' % ('smp', 'OK' if not miss else 'FAIL, missing : %s' % miss))
bad += 1 if miss else 0
sys.exit(1 if bad else 0)
