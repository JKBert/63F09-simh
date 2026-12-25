/* m63f09_geth.c: gigabit Ethernet MAC 63F63 of the companion FPGA

   Copyright (c) 2026, Dr. BERTRAND Joël and Claude (Anthropic)

       Permission is hereby granted, free of charge, to any person obtaining a
       copy of this software and associated documentation files (the "Software"),
       to deal in the Software without restriction, including without limitation
       the rights to use, copy, modify, merge, publish, distribute, sublicense,
       and/or sell copies of the Software, and to permit persons to whom the
       Software is furnished to do so, subject to the following conditions:

       The above copyright notice and this permission notice shall be included in
       all copies or substantial portions of the Software.

       THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
       IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
       FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
       THE AUTHORS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
       IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
       CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

   Source: the VHDL of the companion (63F63.vhd) and ETH.md.  Slot 3 of the companion ($E:0001:8000 + 8 r) : a MAC master of the
   memory of the companion through descriptor rings of 16 bytes, big-endian.  Behind its PHY : ATTACH GETH <device> (a network of
   sim_ether : nat:, tap:, eth0...) or SET GETH LOOP (each frame sent is received again), else nothing (no link).
   Modelled : the rings, gathering (CONT), the checksums of the transmitter and of the receiver, the segmentation (TSO, USO),
   insertion and removal of the VLAN tag, the filter, the coalescing of the interrupts, the counters, the received PAUSE and the
   one the software asks for, the MDIO (PHY at address 0, with the indirect registers).
   Not modelled : the thinning of the acknowledgements and the joining of the received segments (ATHIN, GRO : the registers are
   kept, the frames are delivered one by one, as with both at 0), the automatic PAUSE, the errors of the wire.
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"
#include "sim_ether.h"

#define ID_63F63        0x63F63001u
#define MTU_MAX         9018
#define MTU_DEF         1518
#define MAX_SEG         8
#define MAX_TSO_SEG     32
#define BUF_SIZE        (65535 + 256)

#define CTRL_TX_EN      0x001
#define CTRL_RX_EN      0x002
#define CTRL_PROMISC    0x004
#define CTRL_ALLMULTI   0x008
#define CTRL_BC_EN      0x010
#define CTRL_ACCEPT_ERR 0x020
#define CTRL_RX_CSUM    0x040
#define CTRL_UDP6_ZERO  0x080
#define CTRL_VLAN_STRIP 0x400

#define IRQ_TX          0x01
#define IRQ_RX          0x02
#define IRQ_DROP        0x04
#define IRQ_LINK        0x08
#define IRQ_MDIO        0x10

/* counters, registers 24 to 37 */
enum { C_TX, C_REFUSED, C_RX, C_FILTERED, C_CRC, C_RUNT, C_LONG, C_LOST, C_NODESC, C_PHYE, C_TRUNC, C_RECLOST, C_WIRE, C_CSUM, NCNT };

extern DEVICE geth_dev;
static UNIT geth_unit[4];                               /* 0 : the network, 1 : the transmitter, 2 : MDIO, 3 : coalescing */
#define NETU    geth_unit[0]
#define TXU     geth_unit[1]
#define MDU     geth_unit[2]
#define COALU   geth_unit[3]

static struct {
    uint32 ctrl, irq_st, irq_en, mtu, csum_start, coal, athin, gro, gromax, pctl, pth;
    uint32 mac_hi, mac_lo, hash_hi, hash_lo;
    uint32 txb_hi, txb_lo, txsz, txh, txt, rxb_hi, rxb_lo, rxsz, rxh, rxt;
    uint32 cnt[NCNT], tso_pkt, tso_frm, pause_rxn, pause_txn;
    uint32 coal_ev, coal_rdy;
    uint32 md_busy, md_done, md_cmd, md_data;
    uint32 link;
    uint16 phy[32], regcr, ext[512];
    double pause_until;                                 /* sim_gtime */
} g;

static ETH_DEV net;
static ETH_PACK rx_pack;
static int attached = 0, loop = 0;
static uint8 txf[BUF_SIZE], tso_frame[MTU_MAX + 64];

static int32 cycles (double ns)
{
    double c = ns * (double) m63f09_cpu_hz / 1.0e9;

    return c < 1.0 ? 1 : (int32) (c + 0.5);
}

static double byte_ns (void)
{
    uint32 s = (g.ctrl >> 8) & 3;

    return s == 0 ? 800.0 : s == 1 ? 80.0 : 8.0;
}

static void geth_irq (void)
{
    uint32 p = g.irq_st & g.irq_en;

    m63f09_comp_irq (4, (p & (IRQ_DROP | IRQ_LINK | IRQ_MDIO)) || ((p & (IRQ_TX | IRQ_RX)) && ((g.coal & 0xFF) <= 1 || g.coal_rdy)));
}

static void event (uint32 bit)
{
    g.irq_st |= bit;
    if (bit & (IRQ_TX | IRQ_RX)) {                      /* the coalescing : N events or T us after the first */
        uint32 n = g.coal & 0xFF, t = g.coal >> 16;

        if (g.coal_ev < 255)
            g.coal_ev++;
        if (g.coal_ev >= n)
            g.coal_rdy = 1;
        else if (!sim_is_active (&COALU))
            sim_activate (&COALU, cycles ((t ? t : 1) * 1000.0));
    }
    geth_irq ();
}

static t_stat coal_svc (UNIT *uptr)
{
    g.coal_rdy = 1;
    geth_irq ();
    return SCPE_OK;
}

static void count (int k)
{
    g.cnt[k]++;
}

/* The state of the link of the PHY (in-band status) : STATUS bits 3-0 */
static void link_update (void)
{
    uint32 l = (attached || loop) ? 0x0D : 0;           /* link, 1000 Mbit/s, full duplex */

    if (l != g.link) {
        g.link = l;
        event (IRQ_LINK);
    }
}

/* Big-endian fields of the descriptors and of the frames */
static uint32 be16 (const uint8 *p)
{
    return ((uint32) p[0] << 8) | p[1];
}

static void put16 (uint8 *p, uint32 v)
{
    p[0] = (uint8) (v >> 8);
    p[1] = (uint8) v;
}

static t_uint64 desc_addr (uint32 hi, uint32 lo, uint32 index)
{
    return ((((t_uint64) (hi & 0xF) << 32) | lo) + (t_uint64) index * 16) & 0xFFFFFFFF0ULL;
}

/* One's complement sum of n bytes, the first one at the high end of its 16-bit word when off is even */
static uint32 sum16 (const uint8 *p, uint32 n, uint32 sum, uint32 off)
{
    uint32 i;

    for (i = 0; i < n; i++)
        sum += ((i + off) & 1) ? p[i] : (uint32) p[i] << 8;
    return sum;
}

static uint32 fold (uint32 sum)
{
    while (sum >> 16)
        sum = (sum & 0xFFFF) + (sum >> 16);
    return sum;
}

static uint32 crc32_da (const uint8 *a)
{
    uint32 c = 0xFFFFFFFF, i, k;

    for (i = 0; i < 6; i++) {
        c ^= a[i];
        for (k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320 & (0u - (c & 1)));
    }
    return ~c;
}

/* The receiver ------------------------------------------------------------------------------------------------- */

/* The checksums of a received frame : *ip and *l4 set when computed and right, returns 1 when a computed one is wrong */
static int rx_check (const uint8 *f, uint32 len, int *ip, int *l4)
{
    uint32 type, ips = 14, ihl, tot, proto, seg, slen, sum;
    int v4, bad = 0;

    *ip = *l4 = 0;
    if (len < 34)
        return 0;
    type = be16 (f + 12);
    if (type == 0x8100) {
        type = be16 (f + 16);
        ips = 18;
    }
    v4 = type == 0x0800 && (f[ips] >> 4) == 4 && (f[ips] & 15) >= 5;
    if (v4) {
        ihl = 4 * (f[ips] & 15);
        if (ips + ihl > len)
            return 0;
        if (fold (sum16 (f + ips, ihl, 0, 0)) == 0xFFFF)
            *ip = 1;
        else
            bad = 1;
        tot = be16 (f + ips + 2);
        if (tot <= ihl || ips + tot > len || (f[ips + 6] & 0x3F) || f[ips + 7])
            return bad;
        proto = f[ips + 9];
        seg = ips + ihl;
        slen = tot - ihl;
        sum = (proto == 6 || proto == 17) ? sum16 (f + ips + 12, 8, proto + slen, 0) : 0;
        if (!(proto == 6 && slen >= 20) && !(proto == 17 && slen >= 8 && be16 (f + seg + 6)) &&
            !((proto == 1 || proto == 2) && slen >= 4))
            return bad;
    } else {
        if (type != 0x86DD || (f[ips] >> 4) != 6 || ips + 40 > len)
            return 0;
        slen = be16 (f + ips + 4);
        proto = f[ips + 6];
        seg = ips + 40;
        if (slen == 0 || seg + slen > len)
            return 0;
        if (!(proto == 6 && slen >= 20) && !(proto == 17 && slen >= 8) && !(proto == 58 && slen >= 4))
            return 0;
        if (proto == 17 && !be16 (f + seg + 6))         /* no checksum : forbidden by IPv6, unless CTRL bit 7 */
            return (g.ctrl & CTRL_UDP6_ZERO) ? 0 : 1;
        sum = sum16 (f + ips + 8, 32, proto + slen, 0);
    }
    if (fold (sum16 (f + seg, slen, sum, 0)) == 0xFFFF)
        *l4 = 1;
    else
        bad = 1;
    return bad;
}

/* A frame from the wire : len bytes, the FCS not included */
static void receive (const uint8 *frame, uint32 len)
{
    static uint8 f[ETH_MAX_JUMBO_FRAME + 64];
    uint8 d[16], mac[6];
    uint32 size, wl, status, tci = 0, raw = 0;
    int bc, mc, own, ip, l4, bad, vtag = 0;
    t_uint64 da, buf;

    if (len < 14 || len > ETH_MAX_JUMBO_FRAME)
        return;
    put16 (mac, g.mac_hi);
    put16 (mac + 2, g.mac_lo >> 16);
    put16 (mac + 4, g.mac_lo);
    own = !memcmp (frame, mac, 6);
    /* PAUSE (802.3x) : obeyed, never given to the software */
    if ((g.pctl & 1) && len >= 18 && be16 (frame + 12) == 0x8808 && be16 (frame + 14) == 1 &&
        (own || !memcmp (frame, "\x01\x80\xC2\x00\x00\x01", 6))) {
        g.pause_rxn++;
        g.pause_until = sim_gtime () + cycles ((double) be16 (frame + 16) * 64.0 * byte_ns ());
        return;
    }
    if (!(g.ctrl & CTRL_RX_EN))
        return;
    bc = !memcmp (frame, "\xFF\xFF\xFF\xFF\xFF\xFF", 6);
    mc = (frame[0] & 1) && !bc;
    if (!((g.ctrl & CTRL_PROMISC) || own || (bc && (g.ctrl & CTRL_BC_EN)))) {
        uint32 n = crc32_da (frame) >> 26;

        if (!(mc && ((g.ctrl & CTRL_ALLMULTI) || (((n & 32) ? g.hash_hi : g.hash_lo) >> (n & 31)) & 1))) {
            count (C_FILTERED);
            return;
        }
    }
    if (len + 4 > g.mtu + 22) {
        count (C_LONG);
        event (IRQ_DROP);
        return;
    }
    memcpy (f, frame, len);
    if ((g.ctrl & CTRL_VLAN_STRIP) && len >= 18 && be16 (f + 12) == 0x8100) {
        vtag = 1;
        tci = be16 (f + 14);
        memmove (f + 12, f + 16, len - 16);
        len -= 4;
    }
    bad = rx_check (f, len, &ip, &l4);
    if (bad && (g.ctrl & CTRL_RX_CSUM) && !(g.ctrl & CTRL_ACCEPT_ERR)) {
        count (C_CSUM);
        event (IRQ_DROP);
        return;
    }
    if (g.rxt == g.rxh) {                               /* no free descriptor */
        count (C_NODESC);
        event (IRQ_DROP);
        return;
    }
    da = desc_addr (g.rxb_hi, g.rxb_lo, g.rxt);
    m63f09_comp_dma_rd (M63F09_IOM_ETH, da, d, 16);
    buf = (((t_uint64) (d[3] & 0xF) << 32) | ((t_uint64) be16 (d + 4) << 16) | be16 (d + 6)) & ~(t_uint64) 7;
    size = be16 (d + 8);
    wl = len > size ? size : len;
    m63f09_comp_dma_wr (M63F09_IOM_ETH, buf, f, wl);
    status = 0x0001 | (mc << 5) | (bc << 6);
    if (wl < len) {
        status |= 0x0080;
        count (C_TRUNC);
        event (IRQ_DROP);
    }
    if (g.ctrl & CTRL_RX_CSUM) {
        if (len > g.csum_start) {
            raw = fold (sum16 (f + g.csum_start, len - g.csum_start, 0, 0));
            if (wl == len && !vtag)
                status |= 0x0200;
        }
        if (wl == len)
            status |= (ip << 10) | (l4 << 11);
    }
    if (vtag) {
        status |= 0x4000;
        raw = tci;
    }
    put16 (d + 10, status);
    put16 (d + 12, len);
    put16 (d + 14, raw);
    m63f09_comp_dma_wr (M63F09_IOM_ETH, da + 10, d + 10, ((g.ctrl & CTRL_RX_CSUM) || vtag) ? 6 : 4);
    g.rxt = (g.rxt + 1 >= g.rxsz) ? 0 : g.rxt + 1;
    count (C_RX);
    event (IRQ_RX);
}

/* The transmitter ---------------------------------------------------------------------------------------------- */

/* A frame leaves the MAC : len bytes without FCS */
static void wire (uint8 *f, uint32 len, int vins, uint32 tci)
{
    static uint8 w[MTU_MAX + 64];

    memcpy (w, f, len);
    if (vins && len >= 12) {
        memmove (w + 16, w + 12, len - 12);
        put16 (w + 12, 0x8100);
        put16 (w + 14, tci);
        len += 4;
    }
    while (len < 60)
        w[len++] = 0;
    g.cnt[C_WIRE]++;
    if (loop)
        receive (w, len);
    else if (attached) {
        ETH_PACK p;

        memset (&p, 0, sizeof (p));
        if (len <= sizeof (p.msg)) {
            memcpy (p.msg, w, len);
            p.len = len;
            eth_write (&net, &p, NULL);
        }
    }
}

/* The checksums asked for by the flags of a descriptor, written in the frame */
static void checksums (uint8 *f, uint32 len, uint32 flags, uint32 ips, uint32 l4s, uint32 l4f, int *nohdr)
{
    if (flags & 0x01) {
        uint32 ihl = 4 * (f[ips] & 15);

        if (ihl < 20 || ips + ihl > len)
            *nohdr = 1;
        else {
            put16 (f + ips + 10, 0);
            put16 (f + ips + 10, ~fold (sum16 (f + ips, ihl, 0, 0)));
        }
    }
    if (flags & 0x12) {                                 /* L4CSUM, or PSEUDO which implies it */
        uint32 field = l4s + l4f, sum = 0, v;

        if (flags & 0x10) {
            static const uint8 proto_of[4] = { 0, 6, 17, 58 };
            int v6 = (f[ips] >> 4) == 6;
            uint32 proto = proto_of[(flags >> 6) & 3];

            if (!proto)
                proto = f[ips + (v6 ? 6 : 9)];
            sum = v6 ? sum16 (f + ips + 8, 32, proto + len - l4s, 0) : sum16 (f + ips + 12, 8, proto + len - l4s, 0);
            put16 (f + field, 0);
        }
        v = ~fold (sum16 (f + l4s, len - l4s, sum, 0)) & 0xFFFF;
        if (!v && (flags & 0x04))
            v = 0xFFFF;
        put16 (f + field, v);
    }
}

/* The segmentation of the packet of txf (len bytes, the header in the first first bytes of the first segment) : the number of
   frames, or 0 when it is refused */
static uint32 segment (uint32 len, uint32 seg0, uint32 flags, uint32 mss, uint32 ips, uint32 l4s, int vins, uint32 tci)
{
    uint32 ver, ihl, thl, hlen, data, off, n = 0, id, seq, udp = (flags >> 2) & 1, proto = udp ? 17 : 6;

    if (mss == 0 || (ips & 1) || (l4s & 1) || ips > 112 || l4s > 112 || l4s < ips + 20 || len < 34)
        return 0;
    ver = txf[ips] >> 4;
    ihl = 4 * (txf[ips] & 15);
    if (ver != 4 && ver != 6)
        return 0;
    if (ver == 4 && (ihl < 20 || ips + ihl != l4s || txf[ips + 9] != proto))
        return 0;
    if (ver == 6 && l4s < ips + 40)
        return 0;
    if (!udp && (l4s + 13 > len || (txf[l4s + 12] >> 4) < 5))
        return 0;
    thl = udp ? 8 : 4 * (txf[l4s + 12] >> 4);
    hlen = l4s + thl;
    if (hlen > 128 || hlen > seg0 || len <= hlen || len - hlen > 65535 || hlen + mss + (vins ? 4 : 0) > g.mtu)
        return 0;
    data = len - hlen;
    id = be16 (txf + ips + 4);
    seq = udp ? 0 : ((uint32) be16 (txf + l4s + 4) << 16) | be16 (txf + l4s + 6);
    for (off = 0; off < data; off += mss, n++) {
        uint32 l = data - off < mss ? data - off : mss, fl = hlen + l;
        uint8 *h = tso_frame;
        int nohdr = 0;

        memcpy (h, txf, hlen);
        memcpy (h + hlen, txf + hlen + off, l);
        if (ver == 4) {
            put16 (h + ips + 2, ihl + thl + l);
            put16 (h + ips + 4, id + n);
        }
        else
            put16 (h + ips + 4, l4s - ips - 40 + thl + l);
        if (udp)
            put16 (h + l4s + 4, 8 + l);
        else {
            put16 (h + l4s + 4, (seq + off) >> 16);
            put16 (h + l4s + 6, seq + off);
            if (off + l < data)
                h[l4s + 13] &= (uint8) ~0x09;           /* FIN and PSH on the last frame only */
            if (off)
                h[l4s + 13] &= (uint8) ~0x80;           /* CWR on the first one only */
        }
        checksums (h, fl, (ver == 4 ? 0x01 : 0) | 0x10 | (udp ? 0x84 : 0x40), ips, l4s, udp ? 6 : 16, &nohdr);
        wire (h, fl, vins, tci);
    }
    g.tso_pkt++;
    g.tso_frm += n;
    return n;
}

/* The next packet of the transmit ring : returns the bytes put on the wire, -1 when there is nothing to do yet */
static int transmit (void)
{
    uint8 d[16], first[16];
    t_uint64 addr[MAX_TSO_SEG + 1];
    uint32 len = 0, seg0 = 0, idx = g.txt, n = 0, status = 0x01, flags, ips, l4s, l4f, mss, i, tci;
    int bad = 0, vins, tso, nohdr = 0, sent = 0;

    if (!(g.ctrl & CTRL_TX_EN) || g.txt == g.txh)
        return -1;
    do {                                                /* all the descriptors of the packet, up to TX_HEAD */
        if (idx == g.txh)
            return -1;                                  /* the last one has not been given yet */
        m63f09_comp_dma_rd (M63F09_IOM_ETH, desc_addr (g.txb_hi, g.txb_lo, idx), d, 16);
        if (!n)
            memcpy (first, d, 16);
        i = be16 (d + 8);
        if (!i)
            bad = 1;
        if (n < MAX_TSO_SEG && len + i <= BUF_SIZE - 256) {
            addr[n] = desc_addr (g.txb_hi, g.txb_lo, idx);
            m63f09_comp_dma_rd (M63F09_IOM_ETH, ((t_uint64) (d[3] & 0xF) << 32) | ((t_uint64) be16 (d + 4) << 16) | be16 (d + 6), txf + len, i);
            len += i;
        }
        else
            bad = 1;
        if (!n)
            seg0 = i;
        n++;
        idx = (idx + 1 >= g.txsz) ? 0 : idx + 1;
    } while ((d[12] & 0x08) && n <= MAX_TSO_SEG);
    mss = be16 (first);
    flags = first[12];
    ips = first[13];
    l4s = first[14];
    l4f = first[15];
    vins = (first[2] >> 7) & 1;
    tci = be16 (first + 10);
    tso = (flags >> 5) & 1;
    if (bad || n > MAX_TSO_SEG || (!tso && (n > MAX_SEG || len + (vins ? 4 : 0) > g.mtu)))
        status = 0x03;
    else if (!tso && (((flags & 0x01) && ((ips & 1) || ips + 20 > len)) ||
                      ((flags & 0x02) && ((l4s & 1) || (l4f & 1) || l4s + l4f + 2 > len)) ||
                      ((flags & 0x10) && ((ips & 1) || ips + 20 > l4s || l4s + l4f + 2 > len))))
        status = 0x07;
    else if (tso) {
        uint32 frames = segment (len, seg0, flags, mss, ips, l4s, vins, tci);

        if (!frames)
            status = 0x03;
        else
            sent = (int) (len + frames * (l4s + 20 + 24));
    }
    else {
        checksums (txf, len, flags, ips, l4s, l4f, &nohdr);
        if (nohdr)
            status = 0x05;
        wire (txf, len, vins, tci);
        sent = (int) (len < 60 ? 60 : len) + 24;
    }
    for (i = 0; i < n && i < MAX_TSO_SEG; i++) {        /* the status in every descriptor of the packet */
        uint8 s[2];

        put16 (s, status);
        m63f09_comp_dma_wr (M63F09_IOM_ETH, addr[i] + 10, s, 2);
    }
    g.txt = idx;
    count ((status & 2) ? C_REFUSED : C_TX);
    event (IRQ_TX);
    return sent;
}

static void tx_kick (void)
{
    if ((g.ctrl & CTRL_TX_EN) && g.txt != g.txh && !sim_is_active (&TXU))
        sim_activate (&TXU, cycles (1000.0));           /* the descriptor and the data from the memory */
}

static t_stat tx_svc (UNIT *uptr)
{
    int n;

    if (sim_gtime () < g.pause_until) {                 /* a PAUSE of the neighbour */
        sim_activate (uptr, (int32) (g.pause_until - sim_gtime ()) + 1);
        return SCPE_OK;
    }
    n = transmit ();
    if (n >= 0 && g.txt != g.txh)
        sim_activate (uptr, cycles ((double) n * byte_ns ()) + cycles (500.0));
    return SCPE_OK;
}

static t_stat net_svc (UNIT *uptr)
{
    double wait = 20000.0;                              /* nothing : look again in 20 us */

    if (!attached)
        return SCPE_OK;
    if (eth_read (&net, &rx_pack, NULL) && rx_pack.len > 0) {
        static uint8 f[ETH_MAX_JUMBO_FRAME + 64];
        uint32 l = rx_pack.len;

        if (l > ETH_MAX_JUMBO_FRAME)
            l = ETH_MAX_JUMBO_FRAME;
        memcpy (f, rx_pack.oversize ? rx_pack.oversize : rx_pack.msg, l);
        while (l < 60)
            f[l++] = 0;
        receive (f, l);
        wait = (double) (l + 24) * byte_ns ();
    }
    sim_activate (uptr, cycles (wait));
    return SCPE_OK;
}

static void net_filter (void)
{
    ETH_MAC a[3];

    if (!attached)
        return;
    put16 (a[0], g.mac_hi);
    put16 (a[0] + 2, g.mac_lo >> 16);
    put16 (a[0] + 4, g.mac_lo);
    memset (a[1], 0xFF, 6);
    memcpy (a[2], "\x01\x80\xC2\x00\x00\x01", 6);
    eth_filter (&net, 3, a, (g.ctrl & CTRL_ALLMULTI) != 0 || g.hash_hi || g.hash_lo, (g.ctrl & CTRL_PROMISC) != 0);
}

/* MDIO : a PHY at address 0 (the DP83867 of the board), registers and indirect registers (REGCR $0D, ADDAR $0E) */
static void phy_reset (void)
{
    memset (g.phy, 0, sizeof (g.phy));
    memset (g.ext, 0, sizeof (g.ext));
    g.regcr = 0;
    g.phy[0] = 0x1140;                                  /* auto-negotiation, full duplex, 1000 */
    g.phy[1] = 0x796D;                                  /* link up, negotiation complete */
    g.phy[2] = 0x2000;
    g.phy[3] = 0xA231;
    g.phy[4] = 0x01E1;
    g.phy[5] = 0xC1E1;
    g.phy[9] = 0x0300;
    g.phy[10] = 0x3800;
    g.phy[17] = 0xAC02;                                 /* PHYSTS : 1000, full duplex, link */
    g.ext[0x86] = 0x0077;                               /* RGMIIDCTL */
}

static t_stat md_svc (UNIT *uptr)
{
    uint32 op = (g.md_cmd >> 28) & 3, phy = (g.md_cmd >> 23) & 31, reg = (g.md_cmd >> 18) & 31;
    uint16 *p = &g.phy[reg];

    if (reg == 14 && (g.regcr >> 14))                   /* ADDAR with a data function : the register addressed */
        p = &g.ext[g.phy[14] & 0x1FF];
    g.md_data = 0xFFFF;                                 /* no PHY at this address */
    if (phy == 0) {
        if (op == 1) {
            *p = (uint16) g.md_cmd;
            if (reg == 13)
                g.regcr = *p;
            if (reg == 0)
                g.phy[0] &= 0x7DFF;                     /* reset and restart clear themselves */
        }
        g.md_data = *p;
    }
    g.md_busy = 0;
    g.md_done = 1;
    event (IRQ_MDIO);
    return SCPE_OK;
}

/* Registers ---------------------------------------------------------------------------------------------------- */

static void rings_reset (void)
{
    sim_cancel (&TXU);
    sim_cancel (&COALU);
    g.txh = g.txt = g.rxh = g.rxt = 0;
    g.coal_ev = g.coal_rdy = 0;
    g.pause_until = 0.0;
}

static uint32 geth_rd (int reg, int hi)
{
    if (reg >= 24 && reg <= 37)
        return g.cnt[reg - 24];
    switch (reg) {
    case 0: return ID_63F63;
    case 1: return g.ctrl;
    case 2: return g.link | (g.md_busy << 8);
    case 3: return g.irq_st;
    case 4: return g.irq_en;
    case 5: return g.mac_hi;
    case 6: return g.mac_lo;
    case 7: return g.hash_hi;
    case 8: return g.hash_lo;
    case 9: return g.txb_hi;
    case 10: return g.txb_lo;
    case 11: return g.txsz;
    case 12: return g.txh;
    case 13: return g.txt;
    case 14: return g.rxb_hi;
    case 15: return g.rxb_lo;
    case 16: return g.rxsz;
    case 17: return g.rxh;
    case 18: return g.rxt;
    case 19: return g.mtu;
    case 20: return g.md_busy << 31;
    case 21: return g.md_data | (g.md_done << 16);
    case 22: return g.csum_start;
    case 23: return g.coal;
    case 38: return g.pth;
    case 40: return g.athin;
    case 41: return g.gro;
    case 42: return g.gromax;
    case 43: return g.pctl;
    case 57: return g.tso_pkt;
    case 58: return g.tso_frm;
    case 59: return g.pause_rxn;
    case 60: return g.pause_txn;
    default: return 0;
    }
}

static void geth_wr (int reg, int hi, uint32 v)
{
    switch (reg) {
    case 1:
        g.ctrl = v & 0x7FF;
        if (v & 0x80000000)
            rings_reset ();
        net_filter ();
        tx_kick ();
        break;
    case 3:
        g.irq_st &= ~v;
        if (!(g.irq_st & (IRQ_TX | IRQ_RX))) {
            sim_cancel (&COALU);
            g.coal_ev = g.coal_rdy = 0;
        }
        geth_irq ();
        break;
    case 4: g.irq_en = v & 0x1F; geth_irq (); break;
    case 5: g.mac_hi = v & 0xFFFF; net_filter (); break;
    case 6: g.mac_lo = v; net_filter (); break;
    case 7: g.hash_hi = v; net_filter (); break;
    case 8: g.hash_lo = v; net_filter (); break;
    case 9: g.txb_hi = v & 0xF; break;
    case 10: g.txb_lo = v; break;
    case 11: g.txsz = v & 0xFFFF; break;
    case 12: g.txh = v & 0xFFFF; tx_kick (); break;
    case 14: g.rxb_hi = v & 0xF; break;
    case 15: g.rxb_lo = v; break;
    case 16: g.rxsz = v & 0xFFFF; break;
    case 17: g.rxh = v & 0xFFFF; break;
    case 19:
        v &= 0xFFFF;
        g.mtu = v > MTU_MAX ? MTU_MAX : v < 64 ? 64 : v;
        break;
    case 20:
        if ((v & 0x80000000) && !g.md_busy) {
            g.md_cmd = v;
            g.md_busy = 1;
            g.md_done = 0;
            sim_activate (&MDU, cycles (25600.0));
        }
        break;
    case 22: g.csum_start = v & 0xFE; break;
    case 23: g.coal = v & 0xFFFF00FF; geth_irq (); break;
    case 24: memset (g.cnt, 0, sizeof (g.cnt)); break;
    case 38: g.pth = v; break;
    case 39: {                                          /* the software asks for a PAUSE frame */
        uint8 p[60];

        memset (p, 0, sizeof (p));
        memcpy (p, "\x01\x80\xC2\x00\x00\x01", 6);
        put16 (p + 6, g.mac_hi);
        put16 (p + 8, g.mac_lo >> 16);
        put16 (p + 10, g.mac_lo);
        put16 (p + 12, 0x8808);
        put16 (p + 14, 1);
        put16 (p + 16, v);
        g.pause_txn++;
        wire (p, 60, 0, 0);
        break;
    }
    case 40: g.athin = v & 0xFFFF0001; break;
    case 41: g.gro = v & 0xFFFF0001; break;
    case 42: g.gromax = v & 0x00FFFFFF; break;
    case 43: g.pctl = v & 0xFFFFFF07; net_filter (); break;
    case 57: g.tso_pkt = g.tso_frm = 0; break;
    case 59: g.pause_rxn = g.pause_txn = 0; break;
    default: break;
    }
}

/* RST_n of the companion, or a reset of the system */
static void geth_hw_reset (void)
{
    sim_cancel (&MDU);
    rings_reset ();
    memset (&g, 0, sizeof (g));
    g.ctrl = CTRL_BC_EN;
    g.mtu = MTU_DEF;
    g.csum_start = 14;
    g.txsz = g.rxsz = 2;
    g.athin = 0x00FA0000;
    g.gro = 0x00320000;
    g.gromax = 0x0020B3B0;
    g.pctl = 0xFFFF0000;
    g.pth = 0x02000600;
    phy_reset ();
    g.link = (attached || loop) ? 0x0D : 0;
    m63f09_comp_irq (4, 0);
}

static const m63f09_comp_slot_t geth_slot = { geth_rd, geth_wr, geth_hw_reset, 0 };

static t_stat geth_reset (DEVICE *dptr)
{
    m63f09_comp_slot (3, &geth_slot);
    geth_hw_reset ();
    if (attached)
        sim_activate (&NETU, cycles (20000.0));
    return SCPE_OK;
}

/* SCP ----------------------------------------------------------------------------------------------------------- */

static t_stat geth_attach (UNIT *uptr, CONST char *cptr)
{
    t_stat r;
    char *tptr;

    if (uptr != &NETU)
        return SCPE_NOATT;
    tptr = (char *) malloc (strlen (cptr) + 1);
    if (tptr == NULL)
        return SCPE_MEM;
    strcpy (tptr, cptr);
    r = eth_open (&net, cptr, &geth_dev, 0);
    if (r != SCPE_OK) {
        free (tptr);
        return r;
    }
    uptr->filename = tptr;
    uptr->flags |= UNIT_ATT;
    attached = 1;
    loop = 0;
    net_filter ();
    link_update ();
    sim_activate (uptr, cycles (20000.0));
    return SCPE_OK;
}

static t_stat geth_detach (UNIT *uptr)
{
    if (uptr != &NETU || !(uptr->flags & UNIT_ATT))
        return SCPE_OK;
    sim_cancel (uptr);
    eth_close (&net);
    attached = 0;
    free (uptr->filename);
    uptr->filename = NULL;
    uptr->flags &= ~UNIT_ATT;
    link_update ();
    return SCPE_OK;
}

static t_stat geth_set_loop (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    if (val && attached)
        return sim_messagef (SCPE_ARG, "Detach GETH first\n");
    loop = val;
    link_update ();
    return SCPE_OK;
}

static t_stat geth_show_wire (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "%s\n", loop ? "loopback" : attached ? "network" : "nothing behind the PHY");
    return SCPE_OK;
}

static t_stat geth_help_attach (FILE *st, DEVICE *dptr, UNIT *uptr, int32 flag, const char *cptr)
{
    return eth_attach_help (st, dptr, uptr, flag, cptr);
}

static UNIT geth_unit[4] = {
    { UDATA (&net_svc, UNIT_ATTABLE | UNIT_IDLE, 0) },
    { UDATA (&tx_svc, 0, 0) },
    { UDATA (&md_svc, 0, 0) },
    { UDATA (&coal_svc, 0, 0) }
};

static REG geth_reg[] = {
    { HRDATAD (CTRL, g.ctrl, 11, "CTRL") },
    { HRDATAD (IRQST, g.irq_st, 5, "IRQ_STATUS") },
    { HRDATAD (IRQEN, g.irq_en, 5, "IRQ_MASK") },
    { HRDATAD (TXHEAD, g.txh, 16, "TX_HEAD") },
    { HRDATAD (TXTAIL, g.txt, 16, "TX_TAIL") },
    { HRDATAD (RXHEAD, g.rxh, 16, "RX_HEAD") },
    { HRDATAD (RXTAIL, g.rxt, 16, "RX_TAIL") },
    { BRDATAD (CNT, g.cnt, 10, 32, NCNT, "counters, registers 24 to 37") },
    { NULL }
};

static MTAB geth_mod[] = {
    { MTAB_XTD | MTAB_VDV, 1, NULL, "LOOP", &geth_set_loop, NULL, NULL, "Each frame sent is received again" },
    { MTAB_XTD | MTAB_VDV, 0, NULL, "NOLOOP", &geth_set_loop, NULL, NULL, "Nothing behind the PHY, or the attached network" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "WIRE", NULL, NULL, &geth_show_wire, NULL, "What is behind the PHY" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "ETH", NULL, NULL, &eth_show, NULL, "Network devices of the host" },
    { 0 }
};

static const char *geth_description (DEVICE *dptr)
{
    return "gigabit Ethernet MAC 63F63 of the companion";
}

DEVICE geth_dev = {
    "GETH", geth_unit, geth_reg, geth_mod,
    4, 16, 8, 1, 16, 8,
    NULL, NULL, &geth_reset, NULL, &geth_attach, &geth_detach,
    NULL, DEV_ETHER | DEV_DEBUG, 0, NULL, NULL, NULL, NULL, &geth_help_attach, NULL, &geth_description
};
