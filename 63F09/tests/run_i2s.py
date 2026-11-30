#!/usr/bin/env python3
"""run_i2s.py [-v] [--rtl] : I2S 63F35.

  Copyright (C) 2026 Dr. BERTRAND Joël, Claude

  i2s.s      without a codec (SD_IN at 0) : registers after the reset, the transmit FIFO filled while the transmitter is off
             (4096 bytes kept, TXFULL), thresholds and IRQ, transmission until TXUNDER, the stop of the clocks at the end of
             the frame, reception of zeros until RXHIGH, then until RXOVER (the FIFO full).  --rtl compares it with the RTL
             emulator (variable SOC63F09).
  i2sloop.s  SET I2S LOOP, ATTACH I2S file.wav, SET I2S PLAY="cat > file" (simulator only) : eight 16-bit samples received as
             they were sent, the same samples in the WAV file (46875 Hz, 16 bits, little-endian) and through the pipe (s16be).
"""
import os, re, struct, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'BIN', 'm63f09')
BIN = os.path.expanduser('~/cvs/gcc/build/bin')
EMU = os.environ.get('SOC63F09') or os.path.expanduser('~/cvs/gcc/work_63f09/install_20261130/soc63f09.rtl')
verbose = '-v' in sys.argv
RES = 0xFFFFC0100
WANT_I2S = bytes.fromhex('220003' '1000' '30' '32' 'B2' '66' '0000' '22' '00' '22' '1000' '0B' '03' 'FF')
SAMPLES = bytes.fromhex('123456789ABCDEF00001FFFF80007FFF')


def build(tmp, name):
    s = os.path.join(HERE, 'i2s', name + '.s')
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
    open(ini, 'w').write(body + 'dump %s %x-%x\ndetach i2s\nquit\n' % (out, RES, RES + n - 1))
    try:
        r = subprocess.run([SIM, ini], capture_output=True, text=True, timeout=60, stdin=subprocess.DEVNULL)
        if verbose:
            print(r.stdout)
    except subprocess.TimeoutExpired:
        return b''
    return open(out, 'rb').read() if os.path.exists(out) else b''


bad = 0
tmp = tempfile.mkdtemp()

elf = build(tmp, 'i2s')
got = simh(tmp, 'i2s', 'load %s\nboot cpu\n' % elf, len(WANT_I2S))
ok = got == WANT_I2S
msg = '%-8s %s' % ('i2s', 'OK' if ok else 'FAIL %s' % got.hex())
bad += 0 if ok else 1
if '--rtl' in sys.argv:
    r = subprocess.run([EMU, '--ncpus', '2', '--elf', elf, '--ticks', '2500000000', '--peek', '0x%X:%d' % (RES, len(WANT_I2S))],
                       capture_output=True, text=True, timeout=3600)
    ref = bytearray()
    for line in (r.stdout + r.stderr).splitlines():
        m = re.match(r'([0-9A-F]{9}): ((?:[0-9A-F]{2} ?)+)', line)
        if m:
            ref += bytes(int(t, 16) for t in m.group(2).split())
    same = bytes(ref[:len(WANT_I2S)]) == got
    msg += ' ; RTL %s' % ('same' if same else 'DIFFERENT %s' % bytes(ref[:len(WANT_I2S)]).hex())
    bad += 0 if same else 1
print(msg)

elf = build(tmp, 'i2sloop')
wav, raw = os.path.join(tmp, 'l.wav'), os.path.join(tmp, 'pipe_{FORMAT}_{RATE}.raw')
got = simh(tmp, 'i2sloop', 'set i2s loop\nattach i2s %s\nset i2s play="cat > %s"\nload %s\nboot cpu\n' % (wav, raw, elf), 17)
ok = got == SAMPLES + b'\xff'
w = open(wav, 'rb').read() if os.path.exists(wav) else b''
le = b''.join(SAMPLES[i:i + 2][::-1] for i in range(0, 16, 2))
wav_ok = (len(w) == 60 and w[:4] == b'RIFF' and struct.unpack('<HHIIHH', w[20:36]) == (1, 2, 46875, 46875 * 4, 4, 16)
          and w[36:40] == b'data' and struct.unpack('<I', w[40:44])[0] == 16 and w[44:] == le)
p = os.path.join(tmp, 'pipe_s16be_46875.raw')
pipe_ok = os.path.exists(p) and open(p, 'rb').read() == SAMPLES
print('%-8s %s' % ('i2sloop', 'OK (received, WAV, pipe)' if ok and wav_ok and pipe_ok else
                   'FAIL received %s, WAV %s, pipe %s' % (got.hex(), wav_ok, pipe_ok)))
bad += 0 if ok and wav_ok and pipe_ok else 1
sys.exit(1 if bad else 0)
