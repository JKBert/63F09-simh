#!/usr/bin/env python3
"""run_comp_eth.py [-v] : the gigabit MAC 63F63 of the companion (m63f09_geth.c), in loopback : the program writes the descriptors and
the frames in the memory of the companion and drives the registers ; the frames received, their descriptors, the counters and the
MDIO are compared with what a reference written here expects.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude
"""
import os, struct, subprocess, sys, tempfile, types

HERE = os.path.dirname(os.path.abspath(__file__))
argv, sys.argv = sys.argv, [sys.argv[0]]
M = types.ModuleType('run_mmu')         # the helpers of run_mmu.py (assembler, mapping of the pages), without its cases
M.__file__ = os.path.join(HERE, 'run_mmu.py')
exec(open(M.__file__).read().split('\nbad = 0\n')[0], M.__dict__)
sys.argv = argv
AM, W, R = M.AM, M.W, M.R

MAC = bytes.fromhex('020000000001')
SRC = MAC
TXR, RXR, TXBUF, RXBUF, ENTRIES = 0x0000, 0x0200, 0x1000, 0x4000, 32
PAGES = 12
IP4A, IP4B = bytes([10, 0, 0, 1]), bytes([10, 0, 0, 2])


def csum(data, seed=0):
    if len(data) & 1:
        data += b'\0'
    s = seed + sum(struct.unpack('>%dH' % (len(data) // 2), data))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return s


def eth(dst, typ, payload):
    return dst + SRC + struct.pack('>H', typ) + payload


def ipv4(proto, payload, ident=7):
    h = bytearray(struct.pack('>BBHHHBBH', 0x45, 0, 20 + len(payload), ident, 0x4000, 64, proto, 0) + IP4A + IP4B)
    h[10:12] = struct.pack('>H', ~csum(bytes(h)) & 0xFFFF)
    return bytes(h) + payload


def pseudo(proto, n):
    return csum(IP4A + IP4B + struct.pack('>HH', proto, n))


def udp(data, good=True):
    u = bytearray(struct.pack('>HHHH', 1000, 2000, 8 + len(data), 0) + data)
    v = ~csum(bytes(u), pseudo(17, len(u))) & 0xFFFF
    u[6:8] = struct.pack('>H', v if good else v ^ 0x0101)
    return bytes(u)


def tcp(data, seq, flags):
    t = bytearray(struct.pack('>HHIIBBHHH', 1000, 80, seq, 99, 0x50, flags, 512, 0, 0) + data)
    t[16:18] = struct.pack('>H', ~csum(bytes(t), pseudo(6, len(t))) & 0xFFFF)
    return bytes(t)


def pad(f):
    return f + bytes(max(0, 60 - len(f)))


def cases():
    """The packets given to the transmitter : (segments, flags, IP_START, L4_START, L4_FIELD, extra of the first descriptor),
    the statuses expected in the descriptors, the frames expected in reception (bytes, status, TCI)."""
    tx, st, rx = [], [], []

    def send(segs, want, flags=0, ips=0, l4s=0, l4f=0, mss=0, vins=None):
        tx.append((segs, flags, ips, l4s, l4f, mss, vins))
        st.extend([want] * len(segs))

    def got(f, ip=0, l4=0, tci=None):
        s = 0x0001 | (ip << 10) | (l4 << 11)
        if f[:6] == b'\xff' * 6:
            s |= 0x40
        s |= 0x4000 if tci is not None else 0x0200
        rx.append((f, s, tci))

    # 1 : a plain frame in two segments at odd addresses
    f = eth(MAC, 0x88B5, bytes(range(200)))
    send([f[:31], f[31:]], 0x01)
    got(f)
    # 2 : UDP, the sums of the header and of the datagram by the MAC, the seed of the pseudo-header in the field
    data = bytes((i * 7) & 255 for i in range(333))
    want = eth(MAC, 0x0800, ipv4(17, udp(data)))
    f = bytearray(want)
    f[24:26] = b'\0\0'
    f[40:42] = struct.pack('>H', pseudo(17, 8 + len(data)))
    send([bytes(f)], 0x01, flags=0x07, ips=14, l4s=34, l4f=6)
    got(want, 1, 1)
    # 3 : the same with PSEUDO : the field is ignored
    f[40:42] = b'\xAB\xCD'
    send([bytes(f)], 0x01, flags=0x15, ips=14, l4s=34, l4f=6)
    got(want, 1, 1)
    # 4 : a wrong sum, not asked to the MAC : the frame is not given to the software
    send([eth(MAC, 0x0800, ipv4(17, udp(data, False)))], 0x01)
    # 5 : another address : filtered
    send([eth(bytes.fromhex('020000000002'), 0x88B5, bytes(60))], 0x01)
    # 6 : broadcast, short : padded to 60
    f = eth(b'\xff' * 6, 0x0806, bytes(range(28)))
    send([f], 0x01)
    got(pad(f))
    # 7 : TCP segmentation : 2500 bytes of data, 1000 per frame, FIN and PSH on the last, CWR on the first
    data = bytes((i * 11 + 3) & 255 for i in range(2500))
    big = bytearray(eth(MAC, 0x0800, ipv4(6, tcp(data, 0xFFFFFC00, 0x99))))
    big[24:26] = b'\0\0'
    send([bytes(big[:54 + 700]), bytes(big[54 + 700:54 + 1900]), bytes(big[54 + 1900:])], 0x01, flags=0x20, ips=14, l4s=34,
         l4f=16, mss=1000)
    for k in range(3):
        d = data[1000 * k:1000 * k + 1000]
        fl = 0x10 | (0x80 if k == 0 else 0) | (0x09 if k == 2 else 0)
        got(eth(MAC, 0x0800, ipv4(6, tcp(d, (0xFFFFFC00 + 1000 * k) & 0xFFFFFFFF, fl), 7 + k)), 1, 1)
    # 8 : a tag of VLAN inserted, removed by the receiver
    f = eth(MAC, 0x88B5, bytes(range(100)))
    send([f], 0x01, vins=0x2123)
    got(f, tci=0x2123)
    # 8 bis : IPv6 : UDP with PSEUDO (the protocol read in the header), TCP segmented in two frames
    a6, b6 = bytes([0xFE, 0x80] + [0] * 13 + [1]), bytes([0xFE, 0x80] + [0] * 13 + [2])

    def v6(nxt, seg, field, good=True):
        t = bytearray(seg)
        v = ~csum(bytes(t), csum(a6 + b6 + struct.pack('>HH', nxt, len(t)))) & 0xFFFF
        t[field:field + 2] = struct.pack('>H', v)
        return eth(MAC, 0x86DD, struct.pack('>IHBB', 0x60000000, len(t), nxt, 64) + a6 + b6 + bytes(t))

    data = bytes((i * 5 + 1) & 255 for i in range(91))
    want = v6(17, struct.pack('>HHHH', 1000, 2000, 8 + len(data), 0) + data, 6)
    f = bytearray(want)
    f[60:62] = b'\x12\x34'
    send([bytes(f)], 0x01, flags=0x14, ips=14, l4s=54, l4f=6)
    got(want, 0, 1)
    data = bytes((i * 13) & 255 for i in range(700))
    head = struct.pack('>HHIIBBHHH', 1000, 80, 5000, 99, 0x50, 0x18, 512, 0, 0)
    big = eth(MAC, 0x86DD, struct.pack('>IHBB', 0x60000000, 20 + len(data), 6, 64) + a6 + b6 + head + data)
    send([big], 0x01, flags=0x20, ips=14, l4s=54, l4f=16, mss=400)
    for k in range(2):
        d = data[400 * k:400 * k + 400]
        t = struct.pack('>HHIIBBHHH', 1000, 80, 5000 + 400 * k, 99, 0x50, 0x10 | (0x08 if k else 0), 512, 0, 0) + d
        got(v6(6, t, 16), 0, 1)
    # 9 : refused : a segment of no byte ; an odd offset of a checksum
    send([f[:20], b''], 0x03)
    send([f], 0x07, flags=0x02, ips=14, l4s=35, l4f=6)
    return tx, st, rx


def program():
    tx, st, rx = cases()
    mem = {}
    n, at = 0, TXBUF
    for segs, flags, ips, l4s, l4f, mss, vins in tx:
        for k, s in enumerate(segs):
            d = bytearray(struct.pack('>QHHBBBB', at + 1, len(s), 0, flags if k == 0 else 0, ips, l4s, l4f))
            if k < len(segs) - 1:
                d[12] |= 0x08
            if k == 0:
                d[0:2] = struct.pack('>H', mss)
                if vins is not None:
                    d[2] |= 0x80
                    d[10:12] = struct.pack('>H', vins)
            mem[TXR + 16 * n] = bytes(d)
            mem[at + 1] = s             # an odd address of byte
            at = (at + len(s) + 8) & ~7
            n += 1
    assert n < ENTRIES and at < RXBUF
    for i in range(ENTRIES):
        mem[RXR + 16 * i] = struct.pack('>QHHHH', RXBUF + 0x800 * i, 0x800, 0, 0, 0)

    body = M.PRELUDE
    for k in range(1, 16):              # a long program
        body += M.mapping(0, 0xFFFF0000 + k * 0x1000, 0xFFFFF0 + k, AM | M.X | R) if k < 15 else ''
    body += M.common_maps([0])
    body += M.mapping(0, 0xFFFE1000, 0xFFFFE1, AM | W | R)
    body += M.mapping(0, 0xFFFC1000, 0xE00018, AM | W | R)      # slot 3
    for p in range(PAGES):
        body += M.mapping(0, 0xFFF00000 + p * 0x1000, p, AM | W | R)
    body += '\t\tLDA\t\t#$80\n\t\tSTA\t\t>RING\n\t\tLDA\t\t#$03\n\t\tSTA\t\t>LCTRL\n'

    for a in sorted(mem):               # the bytes, by words of 4 aligned
        data = mem[a]
        lo, hi = a, a + len(data)
        while lo < hi and lo & 3:
            body += '\t\tLDA\t\t#$%02X\n\t\tSTA\t\t>$%08X\n' % (data[lo - a], 0xFFF00000 + lo)
            lo += 1
        while lo + 4 <= hi:
            body += '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>$%08X\n' % (data[lo - a:lo - a + 4].hex().upper(), 0xFFF00000 + lo)
            lo += 4
        while lo < hi:
            body += '\t\tLDA\t\t#$%02X\n\t\tSTA\t\t>$%08X\n' % (data[lo - a], 0xFFF00000 + lo)
            lo += 1

    def reg(r, v):
        return '\t\tLDQ\t\t#$%s\n\t\tSTQ\t\t>GETH+%d\n' % (v.to_bytes(4, 'little').hex().upper(), 8 * r)

    body += reg(5, 0x0200) + reg(6, 0x00000001) + reg(10, TXR) + reg(11, ENTRIES) + reg(15, RXR) + reg(16, ENTRIES)
    body += reg(17, ENTRIES - 1) + reg(4, 0x1F)
    body += reg(1, 0x453)               # TX, RX, BC, RX_CSUM, VLAN_STRIP, 1000 Mbit/s is bits 9:8 = 2
    body = body.replace(reg(1, 0x453), reg(1, 0x653))
    body += reg(12, n)
    body += 'WAIT\t\tLDA\t\t>GETH+104\n\t\tCMPA\t#%d\n\t\tBNE\t\tWAIT\n' % n      # TX_TAIL
    # MDIO : read the identifier (register 3) of the PHY 0
    body += reg(20, 0x80000000 | (2 << 28) | (3 << 18))
    body += 'MDW\t\tLDA\t\t>GETH+170\n\t\tBEQ\t\tMDW\n'                           # bit 16 of MDIO_DATA : done
    for i, r in enumerate((21, 2, 3, 18, 24, 25, 26, 27, 37, 36, 57, 58, 0)):
        body += '\t\tLDQ\t\t>GETH+%d\n\t\tSTQ\t\t>RES+%d\n' % (8 * r, 4 * i)
    body += 'END\t\tBRA\t\tEND\n'
    equ = 'LCTRL\tEQU\t$FFFE1021\nGETH\tEQU\t$FFFC1000\n'
    return body + M.EQUS + equ + M.VECT, tx, st, rx, n


asm, tx, st, rx, ndesc = program()
tmp, elf = M.build(asm)
if tmp is None:
    sys.exit(elf)
res, dump = os.path.join(tmp, 'res.bin'), os.path.join(tmp, 'mem.bin')
open(os.path.join(tmp, 's.ini'), 'w').write(
    'set cpu extbase=F00000000\nset cpu extmem=1\nset comp enable\nset comp noiommu\nset comp mem=1\nset geth loop\nload %s\nreset\n'
    'go\ndump %s %X-%X\ndump %s 0-%X\nquit\n' % (elf, res, M.RESULT, M.RESULT + 51, dump, PAGES * 0x1000 - 1))
r = subprocess.run([M.SIM, os.path.join(tmp, 's.ini')], capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=300)
if '-v' in sys.argv:
    print(r.stdout, r.stderr, tmp)
bad = 0


def check(label, got, want):
    global bad
    if got != want:
        bad += 1
        print('FAIL %s : %s, expected %s' % (label, got.hex() if isinstance(got, bytes) else got,
                                             want.hex() if isinstance(want, bytes) else want))
    elif '-v' in sys.argv:
        print('ok   %s' % label)


mem = open(dump, 'rb').read()
res = open(res, 'rb').read()
checks = 0
for i, want in enumerate(st):
    check('status of the transmit descriptor %d' % i, struct.unpack('>H', mem[TXR + 16 * i + 10:TXR + 16 * i + 12])[0], want)
    checks += 1
for i, (f, s, tci) in enumerate(rx):
    d = mem[RXR + 16 * i:RXR + 16 * i + 16]
    _, _, status, length, extra = struct.unpack('>QHHHH', d)
    raw = csum(f[14:]) if tci is None else tci
    check('frame %d : status' % i, status, s)
    check('frame %d : length' % i, length, len(f))
    check('frame %d : sum or TCI' % i, extra, raw)
    got = mem[RXBUF + 0x800 * i:RXBUF + 0x800 * i + len(f)]
    if got != f:
        k = next(k for k in range(len(f)) if got[k] != f[k])
        check('frame %d : byte %d' % (i, k), got[k:k + 8], f[k:k + 8])
    checks += 4
check('no frame more', mem[RXR + 16 * len(rx) + 10:RXR + 16 * len(rx) + 12], b'\0\0')
v = [int.from_bytes(res[4 * i:4 * i + 4], 'little') for i in range(13)]
refused = 2
for label, got, want in (('MDIO_DATA', v[0], 0x1A231), ('STATUS', v[1], 0x0D), ('IRQ_STATUS', v[2] & 0x17, 0x17),
                         ('RX_TAIL', v[3], len(rx)), ('frames sent', v[4], len(tx) - refused), ('refused', v[5], refused),
                         ('received', v[6], len(rx)), ('filtered', v[7], 1), ('wrong sums', v[8], 1),
                         ('frames on the wire', v[9], len(tx) - refused + 3), ('TSO packets', v[10], 2), ('TSO frames', v[11], 5),
                         ('ID', v[12], 0x63F63001)):
    check(label, got, want)
    checks += 1
print('%d checks, %d failed' % (checks + 1, bad))
sys.exit(1 if bad else 0)
