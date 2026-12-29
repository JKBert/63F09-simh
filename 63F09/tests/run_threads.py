#!/usr/bin/env python3
"""run_threads.py [-v] : SET CPU THREADS, one host thread per core (design : ../THREADS.md).

  Copyright (C) 2026 Dr. BERTRAND Joel, Claude

  The runs are not reproducible : each program is run several times, and only what must always hold is checked.

  smp/tear.s         with LOCK around each access, no torn read.
  smp/lock.s         with LOCK, the two cores count to $07D0.
  threads/casb.s     eight cores under a lock taken with CASB count to $3E80.
  threads/wdglock.s  a reset of the watchdog while an idle core holds LOCK : the other cores run again.
  threads/idle.s     eight cores which sleep take little host processor (less than the second which is simulated).
"""
import os, resource, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.environ.get('M63F09_SIM') or os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
TURNS = 10
verbose = '-v' in sys.argv


def build(tmp, name, src):
    s, o, e = (os.path.join(tmp, name + x) for x in ('.s', '.o', '.elf'))
    open(s, 'w').write(open(os.path.join(HERE, src)).read())
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


def run(tmp, elf, cores, addr, n):
    out, ini = os.path.join(tmp, elf + '.bin'), os.path.join(tmp, 's.ini')
    open(out, 'wb').close()
    open(ini, 'w').write('set cpu cores=%d\nset cpu threads\nload %s\nboot cpu\ndump %s %x-%x\nquit\n'
                         % (cores, elf, out, addr, addr + n - 1))
    env = dict(os.environ)
    env.pop('M63F09_INTERLEAVE', None)
    try:
        r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL, env=env)
    except subprocess.TimeoutExpired:
        return None
    if verbose:
        print((r.stdout + r.stderr)[-600:])
    data = open(out, 'rb').read()
    return int.from_bytes(data, 'big') if len(data) == n else None


def check(name, got, want):
    ok = all(g == want for g in got)
    print('%-8s %s' % (name, 'OK (%d runs)' % len(got) if ok else 'FAIL %s, want %s in every run' % (got, want)), flush=True)
    return 0 if ok else 1


tmp = tempfile.mkdtemp()
bad = 0
for name, src, cores, addr, n, want, turns in (('tear', 'smp/tear.s', 2, 0xFFFFC0110, 4, 0, TURNS),
                                               ('lock', 'smp/lock.s', 2, 0xFFFFC0100, 2, 0x07D0, TURNS),
                                               ('casb', 'threads/casb.s', 8, 0xFFFFC0102, 2, 0x3E80, TURNS),
                                               ('wdglock', 'threads/wdglock.s', 2, 0xFFFFC0100, 2, 0x600D, 3)):
    elf = build(tmp, name, src)
    got = []
    for turn in range(turns):
        got.append(run(tmp, elf, cores, addr, n))
        if got[-1] != want:
            break
    bad += check(name, got, want)

# ipi/ipi.asm (run_ipi.py) : the cores do not have equal speeds here, so the waits by counting are made 100 times longer
A09 = os.path.expanduser('~/cvs/gcc/binutils-gdb/test/a09_reference/a09')
CONV = os.path.join(HERE, '..', 'tools', 's09_to_elf.py')
text = open(os.path.join(HERE, 'ipi', 'ipi.asm')).read()
assert 'LDY\t\t#200\nDLY:' in text
open(os.path.join(tmp, 'ipi.asm'), 'w').write(text.replace('LDY\t\t#200\nDLY:', 'LDY\t\t#20000\nDLY:'))
subprocess.run([A09, '-L', '-oF09', '-S', 'ipi.asm'], cwd=tmp, check=True, capture_output=True)
subprocess.run([sys.executable, CONV, 'ipi.s09', 'ipi.elf'], cwd=tmp, check=True, capture_output=True)
got = []
for turn in range(TURNS):
    got.append(run(tmp, os.path.join(tmp, 'ipi.elf'), 4, 0xFFFFC0020, 2))
    if got[-1] != 0x600D:
        break
bad += check('ipi', got, 0x600D)

elf = build(tmp, 'idle', 'threads/idle.s')
before = resource.getrusage(resource.RUSAGE_CHILDREN)
got = run(tmp, elf, 8, 0xFFFFC0100, 2)
after = resource.getrusage(resource.RUSAGE_CHILDREN)
cpu = after.ru_utime + after.ru_stime - before.ru_utime - before.ru_stime
ok = got == 0x600D and cpu < 0.8
print('%-8s %s' % ('idle', 'OK (%.2f s of host processor)' % cpu if ok else 'FAIL %s, %.2f s' % (got, cpu)))
bad += 0 if ok else 1
sys.exit(1 if bad else 0)
