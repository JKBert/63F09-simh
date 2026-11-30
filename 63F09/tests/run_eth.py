#!/usr/bin/env python3
"""run_eth.py [-v] [--rtl] [--nonat] : Ethernet 63F62 and its PHY.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  eth.s   PHY in loopback (SET ETH LOOP) : registers after the reset, management (read of the identifier, write of the control
          register whose reset bit clears itself), frames to the own address (60 bytes, 20 bytes completed to 60, 1518 bytes),
          a frame refused by the address filter, broadcast, multicast refused then accepted (ALLMULTI), NEXT without reading,
          refused transmit commands (TX_ERR), counters, interrupt status, soft reset.  --rtl compares it with the RTL emulator
          run with --eth-loop (variable SOC63F09).
  arp.s   attached to the NAT of the simulator (ATTACH ETH nat:) : an ARP request for the gateway 10.0.2.2, the answer comes back
          (simulator only ; --nonat skips it).
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100
WANT_ETH = bytes.fromhex('0002200000786D2000110001' '0104003C08003B' '0104003C130000' '00' '02010040' '0102004001' '00' '02'
                         '010405EEDEDF' '0602200006' '00050000000000000007' '0B00' '00000702FF')
WANT_ARP = bytes.fromhex('08060002' '0A000202' '0A00020F' 'FF')


def build(tmp, name):
    s = os.path.join(HERE, 'eth', name + '.s')
    o, e = os.path.join(tmp, name + '.o'), os.path.join(tmp, name + '.elf')
    for cmd in ([os.path.join(BIN, 'm6809-unknown-elf-as'), '-m63f09', s, '-o', o],
                [os.path.join(BIN, 'm6809-unknown-elf-ld'), '-m', 'm6809soc', o, '-o', e]):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            sys.exit('build failed: %s' % r.stderr)
    return e


def simh(tmp, name, body, n):
    out = os.path.join(tmp, name + '.bin')
    ini = os.path.join(tmp, name + '.ini')
    open(ini, 'w').write(body + 'dump %s %x-%x\nquit\n' % (out, RES, RES + n - 1))
    try:
        r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=60, stdin=subprocess.DEVNULL)
        if verbose:
            print(r.stdout)
    except subprocess.TimeoutExpired:
        return b''
    return open(out, 'rb').read() if os.path.exists(out) else b''


bad = 0
tmp = tempfile.mkdtemp()

elf = build(tmp, 'eth')
got = simh(tmp, 'eth', 'set eth loop\nload %s\nboot cpu\n' % elf, len(WANT_ETH))
ok = got == WANT_ETH
msg = '%-6s   %s' % ('eth', 'OK' if ok else 'FAIL %s' % got.hex())
bad += 0 if ok else 1
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--eth-loop', '--elf', elf, '--ticks', '1000000000',
                        '--peek', '0x%X:%d' % (RES, len(WANT_ETH))], capture_output=True, text=True, timeout=3600)
    ref = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            ref += bytes(int(t, 16) for t in m.group(2).split())
    same = bytes(ref[:len(WANT_ETH)]) == got
    msg += ' ; RTL %s' % ('same' if same else 'DIFFERENT %s' % bytes(ref[:len(WANT_ETH)]).hex())
    bad += 0 if same else 1
print(msg)

if '--nonat' not in sys.argv:
    elf = build(tmp, 'arp')
    got = simh(tmp, 'arp', 'attach eth nat:\nload %s\nboot cpu\n' % elf, 2 + len(WANT_ARP))
    ok = len(got) == 2 + len(WANT_ARP) and got[2:] == WANT_ARP and (got[0] << 8 | got[1]) >= 60
    print('%-6s   %s' % ('arp', 'OK (answer of %d bytes from 10.0.2.2)' % (got[0] << 8 | got[1]) if ok
                         else 'FAIL %s' % got.hex()))
    bad += 0 if ok else 1
sys.exit(1 if bad else 0)
