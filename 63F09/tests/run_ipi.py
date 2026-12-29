#!/usr/bin/env python3
"""run_ipi.py [-v] : the interrupts between cores (BAC +38, EIRQ14 of the target) on four cores, with the program which also
tests the VHDL (tests/ipi/ipi.asm : see its header for the steps).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude
"""
import os, shutil, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09') if 'M63F09_SIM' not in os.environ else os.environ['M63F09_SIM']
A09 = os.path.expanduser('~/cvs/gcc/binutils-gdb/test/a09_reference/a09')
CONV = os.path.join(HERE, '..', 'tools', 's09_to_elf.py')
verbose = '-v' in sys.argv
# the program waits for the other cores by counting turns, which needs cores of equal speed : not true of SET CPU THREADS
# (run_threads.py runs it with longer waits)
os.environ.pop('M63F09_THREADS', None)

with tempfile.TemporaryDirectory() as d:
    shutil.copy(os.path.join(HERE, 'ipi', 'ipi.asm'), d)
    subprocess.run([A09, '-L', '-oF09', '-S', 'ipi.asm'], cwd=d, check=True, capture_output=True)
    subprocess.run([sys.executable, CONV, 'ipi.s09', 'ipi.elf'], cwd=d, check=True, capture_output=True)
    with open(os.path.join(d, 's.ini'), 'w') as f:
        f.write('set cpu cores=4\n')
        f.write('load ipi.elf\n')
        f.write('reset\n')
        f.write('go\n')
        f.write('dump ipi.out FFFFC0000-FFFFC02FF\n')
        f.write('quit\n')
    r = subprocess.run([SIM, 's.ini'], cwd=d, capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=120)
    out = os.path.join(d, 'ipi.out')
    if not os.path.exists(out):
        print('no dump\n' + r.stdout[-600:])
        sys.exit(1)
    m = open(out, 'rb').read()
    if verbose:
        print(r.stdout)
    result = (m[0x20] << 8) | m[0x21]
    print('RESULT %04X, step %d' % (result, m[0x11]))
    print('ALL OK' if result == 0x600D else 'FAILED')
    sys.exit(0 if result == 0x600D else 1)
