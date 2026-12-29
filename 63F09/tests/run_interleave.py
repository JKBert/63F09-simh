#!/usr/bin/env python3
"""run_interleave.py [-v] : SET CPU INTERLEAVE, the interleaving of the cores between the bus accesses of an instruction.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  smp/tear.s  core 1 writes $0000 and $FFFF in turn into one word, core 0 reads it 2000 times and counts the torn values.
              With LOCK around each access : none, in every mode and with every seed.  Without LOCK : none between instructions
              (INSTRUCTION, the default), some with RANDOM (an access of the other core between the two bytes).
  smp/lock.s  two cores add 1000 each to one counter : $07D0 with LOCK in every mode ; without LOCK some increments are lost,
              the result depends on the seed with RANDOM, and the same seed gives the same result again (reproducible).
"""
import os, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
SEEDS = [1, 2, 3, 4, 5]
verbose = '-v' in sys.argv


def build(tmp, name, src, keep_lock):
    text = open(os.path.join(HERE, 'smp', src)).read()
    if not keep_lock:
        text = '\n'.join(l for l in text.splitlines()
                         if not l.rstrip().endswith(';L') and l.strip() not in ('lock', 'unlock')) + '\n'
    s, o, e = (os.path.join(tmp, name + x) for x in ('.s', '.o', '.elf'))
    open(s, 'w').write(text)
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


def run(tmp, elf, mode, seed, addr, n):
    out, ini = os.path.join(tmp, 'r.bin'), os.path.join(tmp, 's.ini')
    if os.path.exists(out):
        os.remove(out)
    open(ini, 'w').write('set cpu interleave=%s\nset cpu seed=%d\nload %s\nboot cpu\ndump %s %x-%x\nquit\n'
                         % (mode, seed, elf, out, addr, addr + n - 1))
    env = dict(os.environ)
    env.pop('M63F09_INTERLEAVE', None)
    env.pop('M63F09_THREADS', None)                    # the deterministic scheduler is what is tested (run_threads.py : threads)
    r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL, env=env)
    if verbose:
        print(r.stdout[-300:])
    return int.from_bytes(open(out, 'rb').read(), 'big') if os.path.exists(out) else None


bad = 0
tmp = tempfile.mkdtemp()
tear_l, tear_n = build(tmp, 'tear_l', 'tear.s', True), build(tmp, 'tear_n', 'tear.s', False)
lock_l, lock_n = build(tmp, 'lock_l', 'lock.s', True), build(tmp, 'lock_n', 'lock.s', False)

torn_lock = [run(tmp, tear_l, m, s, 0xFFFFC0110, 4) for m, s in [('instruction', 1), ('access', 1)] + [('random', s) for s in SEEDS]]
torn_inst = run(tmp, tear_n, 'instruction', 1, 0xFFFFC0110, 4)
torn_rand = [run(tmp, tear_n, 'random', s, 0xFFFFC0110, 4) for s in SEEDS]
ok = all(t == 0 for t in torn_lock) and torn_inst == 0 and all(t is not None for t in torn_rand) and max(torn_rand) > 0
print('%-6s   %s' % ('tear', 'OK (without LOCK, RANDOM : %s torn reads of 2000 ; with LOCK : none)' % '/'.join(map(str, torn_rand))
                        if ok else 'FAIL with LOCK %s, without %s / %s' % (torn_lock, torn_inst, torn_rand)))
bad += 0 if ok else 1

cnt_lock = [run(tmp, lock_l, m, s, 0xFFFFC0100, 2) for m, s in [('instruction', 1), ('access', 1)] + [('random', s) for s in SEEDS]]
cnt_rand = [run(tmp, lock_n, 'random', s, 0xFFFFC0100, 2) for s in SEEDS]
again = run(tmp, lock_n, 'random', SEEDS[1], 0xFFFFC0100, 2)
ok = all(c == 0x7D0 for c in cnt_lock) and all(c is not None and c < 0x7D0 for c in cnt_rand) and again == cnt_rand[1]
print('%-6s   %s' % ('lock', 'OK (with LOCK $07D0 ; without, RANDOM : %s, the same again with the same seed)'
                        % '/'.join('$%04X' % c for c in cnt_rand) if ok else
                        'FAIL with LOCK %s, without %s, again %s' % (cnt_lock, cnt_rand, again)))
bad += 0 if ok else 1
sys.exit(1 if bad else 0)
