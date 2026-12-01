#!/usr/bin/env python3
"""run_telnet.py [-v] : ATTACH ACIA0 / ACIA1 port, the two serial lines on telnet connections.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  acia/echo.s  ACIA0 sends back each character received, ACIA1 each character plus one (115200 bauds).  Two clients connect, receive
               the banner of the simulator, send a text and read the answer : "bonjour" from ACIA0, "IBM" for "HAL" from ACIA1.
"""
import os, socket, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
verbose = '-v' in sys.argv


def free_port():
    s = socket.socket()
    s.bind(('localhost', 0))
    p = s.getsockname()[1]
    s.close()
    return p


def strip_iac(b):
    """the bytes of the line, without the telnet negotiations"""
    out, i = bytearray(), 0
    while i < len(b):
        if b[i] == 0xFF and i + 1 < len(b):
            i += 3 if b[i + 1] in (0xFB, 0xFC, 0xFD, 0xFE) else 2
            continue
        out.append(b[i])
        i += 1
    return bytes(out)


def talk(port, text):
    s = None
    for _ in range(50):
        try:
            s = socket.create_connection(('localhost', port))
            break
        except OSError:
            time.sleep(0.2)
    if s is None:
        return b'', b''
    s.settimeout(0.3)
    raw, t0 = b'', time.time()                          # the banner : until it names the line and nothing more comes for 0.3 s
    while time.time() - t0 < 10:
        try:
            d = s.recv(4096)
        except OSError:
            d = None
        if d:
            raw += d
        elif b'ACIA' in raw:
            break
    banner = strip_iac(raw)
    s.sendall(text)
    got, t0 = b'', time.time()
    while time.time() - t0 < 10 and len(strip_iac(got)) < len(text):
        try:
            got += s.recv(4096)
        except OSError:
            pass
    s.close()
    return banner, strip_iac(got)


tmp = tempfile.mkdtemp()
o, elf = os.path.join(tmp, 'echo.o'), os.path.join(tmp, 'echo.elf')
for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', os.path.join(HERE, 'acia', 'echo.s'), '-o', o],
            [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', elf]):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        sys.exit('build failed: %s' % r.stderr)
p0, p1 = free_port(), free_port()
ini = os.path.join(tmp, 's.ini')
open(ini, 'w').write('attach acia0 %d\nattach acia1 %d\nload %s\nboot cpu\n' % (p0, p1, elf))
sim = subprocess.Popen([SIM, ini], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
try:
    b0, a0 = talk(p0, b'bonjour')
    b1, a1 = talk(p1, b'HAL')
finally:
    sim.kill()
    out = sim.communicate()[0]
if verbose:
    print(out.decode(errors='replace'), b0, b1)
ok = a0 == b'bonjour' and a1 == b'IBM' and b'ACIA0' in b0 and b'ACIA1' in b1
print('%-6s   %s' % ('echo', 'OK (ACIA0 %r, ACIA1 %r)' % (a0.decode(), a1.decode()) if ok else 'FAIL %r %r %r %r' % (b0, a0, b1, a1)))
sys.exit(0 if ok else 1)
