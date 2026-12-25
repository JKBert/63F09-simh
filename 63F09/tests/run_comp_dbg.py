#!/usr/bin/env python3
"""run_comp_dbg.py [-v] : the debug master 63F99 of the companion on the ACIA1 (m63f09_comp.c), from a C program (dbg/dbg.c).

The requests and the expected responses are built here, from the protocol of 63F99.vhd and tools/cp_proto.py of the companion.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude
"""
import os, re, struct, subprocess, sys, tempfile, zlib

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
verbose = '-v' in sys.argv
INFO, RD, WR, FILL, CRC, MEMTEST, RESET = range(7)


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c


def request(op, addr=0, data=b'', width=1, bad=0):
    body = bytes([0xA5, ({1: 0, 2: 1, 4: 2, 8: 3}[width] << 4) | op]) + struct.pack('>H', len(data)) + addr.to_bytes(5, 'big') + data
    return body + struct.pack('>H', crc16(body) ^ bad)


def response(status, data=b''):
    body = bytes([0x5A, status]) + struct.pack('>H', len(data)) + data
    return (body + struct.pack('>H', crc16(body))).hex()


def info(status_word):
    return response(0, b'63CP' + struct.pack('>HHI', 1, 256, status_word))


pat = bytes(range(16, 80))
fill = b'\x11\x22\x33\x44' * 8
# (name, LINK_CTRL, divisor of ACIA1, request, expected response or '-')
CASES = [
    ('INFO, link held in reset', 0, 0, request(INFO), info(0x02)),
    ('INFO, reset released', 2, 0, request(INFO), info(0x3E)),
    ('WR 64 bytes', 0, 0, request(WR, 0x1000, pat), response(0)),
    ('RD them', 0, 0, request(RD, 0x1000, struct.pack('>H', 64)), response(0, pat)),
    ('RD 8 bytes by 8', 0, 0, request(RD, 0x1008, struct.pack('>H', 8), 8), response(0, pat[8:16])),
    ('FILL by 4', 0, 0, request(FILL, 0x2000, struct.pack('>I', 32) + fill[:4], 4), response(0)),
    ('CRC of the fill', 0, 0, request(CRC, 0x2000, struct.pack('>I', 32)), response(0, struct.pack('>I', zlib.crc32(fill)))),
    ('CRC of nothing', 0, 0, request(CRC, 0x2000, struct.pack('>I', 0)), response(0, b'\0\0\0\0')),
    ('MEMTEST 64 bytes', 0, 0, request(MEMTEST, 0x3000, struct.pack('>I', 64), 8), response(0, b'\0\0\0\0' + b'\xff' * 5)),
    ('register of the map', 2, 0, request(RD, 0xE00078000, struct.pack('>H', 4), 4), response(0, b'\x01\x10\xf7\x63')),
    ('wrong CRC', 0, 0, request(INFO, bad=1), response(1)),
    ('unknown operation', 0, 0, request(9), response(2)),
    ('misaligned', 0, 0, request(RD, 0x1002, struct.pack('>H', 4), 4), response(3)),
    ('wrong length', 0, 0, request(CRC, 0, b'\0\0'), response(3)),
    ('wrong baud rate', 0, 1, request(INFO), '-'),
    ('outside port selected', 4, 0, request(INFO), '-'),
    ('back to the companion', 0, 0, request(RESET, 0, b'\0'), response(0)),
]

tmp = tempfile.mkdtemp()
table = bytearray()
for name, ctrl, div, req, want in CASES:
    table += bytes([ctrl, div]) + struct.pack('>H', len(req)) + req
open(os.path.join(tmp, 'req.h'), 'w').write('#define NREQ %d\nstatic const unsigned char req[] = { %s };\n'
                                             % (len(CASES), ', '.join(str(b) for b in table)))
elf = os.path.join(tmp, 'dbg.elf')
r = subprocess.run([os.path.join(BIN, 'm6809-unknown-elf-gcc'), '-m63f09', '-msoc', '-Os', '-I', tmp,
                    os.path.join(HERE, 'dbg', 'dbg.c'), '-o', elf], capture_output=True, text=True)
if r.returncode:
    sys.exit('build failed: %s' % r.stderr)


def run(setup, n):
    ini = os.path.join(tmp, 's.ini')
    open(ini, 'w').write('%sload %s\nboot cpu\ngo\nquit\n' % (setup, elf))
    out = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=300, stdin=subprocess.DEVNULL).stdout
    if verbose:
        print(out)
    got = re.findall(r'^R([0-9a-f]*-?)\r?$', out, re.M)
    return got + [''] * (n - len(got))


bad = checks = 0
for (name, ctrl, div, req, want), got in zip(CASES, run('set comp enable\nset comp noiommu\n', len(CASES))):
    checks += 1
    ok = got == want or (want == '-' and got == '-')
    bad += 0 if ok else 1
    print('%-28s %s' % (name, 'OK' if ok else 'FAIL got %s want %s' % (got, want)))
# without the companion nothing answers
got = run('', len(CASES))
checks += 1
ok = all(g == '-' for g in got)
bad += 0 if ok else 1
print('%-28s %s' % ('companion disabled', 'OK' if ok else 'FAIL %s' % got))
print('%d checks, %d failed' % (checks, bad))
sys.exit(1 if bad else 0)
