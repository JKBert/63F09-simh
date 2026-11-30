#!/usr/bin/env python3
"""run_pia.py [-v] [--rtl] : the PIA 63F21 n0 (tests/pia/pia.s, assembled by the installed toolchain).

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

Reset values, DDR and data register (inputs pulled up), C2 as an output, the flag of C1 (falling edge, then rising edge with the
interrupt EIRQ19), the flag of C2 as an input, the handshake mode (a read clears C2, an active edge of C1 sets it).  The program
shows its phase on PA3-PA0 ; C1 and C2 are driven by SET PIA0 C1= / C2= on the simulator, and on the RTL emulator (--rtl,
variable SOC63F09) through its --pins socket, following the phase seen on the pins.
"""
import os, re, socket, subprocess, sys, tempfile, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100
WANT = bytes.fromhex('0000F50F3C84040107440' '4A4FF')
NAMES = ['control after reset', 'DDR after reset', 'data, inputs pulled up', 'DDR', 'control C2 output', 'C1 flag (fall)',
         'acknowledged', 'interrupts EIRQ19', 'acknowledged by the handler', 'C2 flag (fall)', 'acknowledged',
         'handshake : C1 flag', 'end mark']


def build(tmp):
    s = os.path.join(HERE, 'pia', 'pia.s')
    o, e = os.path.join(tmp, 'pia.o'), os.path.join(tmp, 'pia.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


def check(got, who):
    bad = 0
    for k, v in enumerate(WANT):
        ok = len(got) > k and got[k] == v
        bad += 0 if ok else 1
        if verbose or not ok:
            print('  %-4s %-32s %s %s (want %02X)' % (who, NAMES[k], 'OK  ' if ok else 'FAIL',
                                                   '%02X' % got[k] if len(got) > k else None, v))
    return bad


def run_rtl(elf):
    tmp = tempfile.mkdtemp()
    pins = os.path.join(tmp, 'pins')
    p = subprocess.Popen([EMU, '--ncpus', '2', '--elf', elf, '--pins', pins + ',wait', '--ticks', '300000000',
                          '--peek', '0x%X:%d' % (RES, len(WANT))], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    while not os.path.exists(pins):
        time.sleep(0.05)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.connect(pins)
    s.sendall(b'unwatch \nwatch pia0.pa\n')
    level = [1] * 8
    done = set()
    # phase : actions (delay in ns after the phase is seen, pin, value)
    acts = {1: [(2000, 'c1', '1'), (4000, 'c1', '0')], 2: [(2000, 'c1', '1')], 3: [(2000, 'c2', '0'), (4000, 'c2', 'z')],
            4: [(2000, 'c1', '0')]}

    def reader():
        buf = b''
        while True:
            try:
                d = s.recv(4096)
            except OSError:
                return
            if not d:
                return
            buf += d
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                m = re.match(rb'(\d+) pia0\.pa(\d) (\d)', line)
                if not m:
                    continue
                ns, bit, v = int(m.group(1)), int(m.group(2)), int(m.group(3))
                level[bit] = v
                ph = level[0] | (level[1] << 1) | (level[2] << 2) | (level[3] << 3)
                if ph in acts and ph not in done and level[4:] == [1, 1, 1, 1]:
                    done.add(ph)
                    for dt, pin, val in acts[ph]:
                        s.sendall(('at %d pia0.%s %s\n' % (ns + dt, pin, val)).encode())
    threading.Thread(target=reader, daemon=True).start()
    out, _ = p.communicate(timeout=3600)
    got = bytearray()
    for line in out.splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            got += bytes(int(t, 16) for t in m.group(2).split())
    return bytes(got[:len(WANT)]), sorted(done)


tmp = tempfile.mkdtemp()
elf = build(tmp)
out = os.path.join(tmp, 'sim.bin')
ini = os.path.join(tmp, 's.ini')
open(ini, 'w').write('load %s\nreset\nstep 20000\nset pia0 c1=1\nstep 2000\nset pia0 c1=0\nstep 20000\nset pia0 c1=1\nstep 20000\n'
                     'set pia0 c2=0\nstep 2000\nset pia0 c2=1\nstep 20000\nset pia0 c1=0\nstep 20000\ndump %s %x-%x\nquit\n'
                     % (elf, out, RES, RES + len(WANT) - 1))
subprocess.run([SIM, ini], capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
got = open(out, 'rb').read() if os.path.exists(out) else b''
bad = check(got, 'sim')
print('simulator: %d of %d values wrong' % (bad, len(WANT)))
if '--rtl' in sys.argv:
    ref, phases = run_rtl(elf)
    b2 = check(ref, 'rtl')
    print('RTL emulator: %d of %d values wrong (phases driven %s)' % (b2, len(WANT), phases))
    bad += b2
sys.exit(1 if bad else 0)
