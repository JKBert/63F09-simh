/* m63f09_eth.c: Ethernet controller 63F62 of the 63F09 SoC, its PHY, and a network behind it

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

   Source: 63F62.vhd and the chapter "Le contrôleur Ethernet 63F62" of the manual.  $FFFE0000, 64 addresses, interrupt EIRQ9
   (INT_STATUS and INT_EN not zero).  Registers (16-bit ones big-endian ; reading the high byte copies the low byte into a
   holding register, which the next read of the low byte returns ; one holding register for all) :
     $00 CTRL     0 RX_EN, 1 TX_EN, 2 BCAST, 3 ALLMULTI, 4 PROMISC, 5 SPEED10, 6 PAUSE_EN (reads 0 : no PAUSE option), 7 RESET
     $01 STATUS   0 RX_AVAIL, 1 TX_IDLE, 2 TX_ERR (cleared by the read), 4 MDIO_BUSY
     $02 INT_EN, $03 INT_STATUS (write 1 clears) : 0 frame received, 1 transmission finished, 2 frame lost, 3 MDIO done
     $04-$09 MAC_ADDR ; $10 RX_DATA ; $11 RX_FLAGS (0 broadcast, 1 multicast, 2 own address) ; $12-$13 RX_LEN ;
     $14 RX_CMD (0 NEXT) ; $15 RX_COUNT ; $18 TX_DATA ; $1A-$1B TX_FREE ; $1C-$1D TX_LEN ; $1E TX_CMD (0 GO) ;
     $20-$29 counters RX_OK, RX_DROP, RX_CRC, RX_LEN, TX_OK (saturating) ; $30 MDIO_CTL (write : 7 START, 6 write, 4-0 PHY
     address ; read : 7 BUSY, 6 write, 4-0) ; $31 MDIO_REG ; $32-$33 MDIO_DATA.  Other addresses read 0.
   Buffers : receive 32 KiB and 128 descriptors (the CRC of a frame occupies the buffer while it arrives), transmit 8 KiB and
   16 descriptors, as the generics of SoC.vhd.  Times (100 Mbit/s, ten times longer with SPEED10) : a frame occupies the wire
   for 8 + max (length, 60) + 4 bytes then 12 bytes of gap, 80 ns a byte ; a management access lasts 25.8 us (MDC at 2.5 MHz).
   The PHY (the model of soc63f09 --eth-loop) : 32 registers of 16 bits, $3100, $786D (link up, 100 Mbit/s full duplex),
   $2000, $A140, the others 0 ; it answers at every PHY address ; the reset bit of register 0 clears itself.
   Behind the PHY : nothing (the frames sent are lost, the counters still count them), SET ETH LOOP (each frame sent is received
   again, as the PHY of soc63f09 --eth-loop), or ATTACH ETH <device> (a network of sim_ether : nat:, tap:, eth0...).  A frame
   received from the network is completed to 60 bytes when shorter (a real network delivers 64 bytes and more, CRC included).
   Not modelled : the PAUSE option (absent from the SoC), errors of the RMII (a received frame always has a good CRC), the
   delays of the crossings between the CPUCLK and RCLK domains, the stop of ETHCLK in the sleep modes 2 and 3.
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"
#include "sim_ether.h"

#define ETH_BASE        0xFFFFE0000ULL
#define ETH_LINE        9                               /* EIRQ9 */

#define RX_SIZE         32768u
#define TX_SIZE         8192u
#define RXD_N           128u
#define TXD_N           16u
#define MAXF            1522u                           /* longest frame, CRC included */
#define MAXF_TX         (MAXF - 4)

#define C_RX_OK         0
#define C_RX_DROP       1
#define C_RX_CRC        2
#define C_RX_LEN        3
#define C_TX_OK         4

#define EV_RX           0x01
#define EV_TX           0x02
#define EV_DROP         0x04
#define EV_MDIO         0x08

static struct {
    uint8 ctrl, int_en, int_st, mac[6], hold, tx_err;
    uint16 cnt[5];
    /* receive : rb start of the frame at the head, rrp read pointer, wc end of the frames kept ; rdw / rdr descriptors */
    uint8 rxmem[RX_SIZE];
    uint16 rxdesc[RXD_N];                               /* 13..11 own, multicast, broadcast ; 10..0 length without the CRC */
    uint32 rb, rrp, wc;
    uint16 rdw, rdr;
    /* transmit : txw write pointer, txc end of the frames given, txr end of the frames sent ; tdw / tdr descriptors */
    uint8 txmem[TX_SIZE];
    uint16 txdesc[TXD_N];
    uint32 txw, txc, txr;
    uint16 tdw, tdr;
    uint32 tx_len;
    int tx_busy;                                        /* a frame on the wire (the unit ETH0 runs) */
    /* management */
    uint8 md_ctl, md_reg, md_busy;
    uint16 md_data;
    uint16 phy[32];
} eth;

static int loop = 0;                                    /* SET ETH LOOP */
static ETH_DEV net;                                     /* ATTACH ETH */
static int attached = 0;
static ETH_PACK rx_pack;

UNIT eth_unit[3];                                       /* 0 : the network (ATTACH ETH), 1 : the transmitter, 2 : the management */
#define NETU    eth_unit[0]
#define TXU     eth_unit[1]
#define MDU     eth_unit[2]
DEVICE eth_dev;

static void phy_reset (void)
{
    memset (eth.phy, 0, sizeof (eth.phy));
    eth.phy[0] = 0x3100;
    eth.phy[1] = 0x786D;
    eth.phy[2] = 0x2000;
    eth.phy[3] = 0xA140;
}

static void eth_irq (void)
{
    m63f09_irq (M63_LINE_EIRQ + ETH_LINE, (eth.int_st & eth.int_en & 0x0F) != 0);
}

static int32 cycles (double ns)
{
    double c = ns * (double) m63f09_cpu_hz / 1.0e9;

    return c < 1.0 ? 1 : (int32) (c + 0.5);
}

/* time of a byte on the wire */
static double byte_ns (void)
{
    return (eth.ctrl & 0x20) ? 800.0 : 80.0;
}

static void count (int k)
{
    if (eth.cnt[k] != 0xFFFF)
        eth.cnt[k]++;
}

/* Receiver : a frame of len bytes, CRC not included (the CRC is good) */
static void receive (const uint8 *f, uint32 len)
{
    uint32 nb = len + 4, i, l = len;
    int own = 1, bc = 1, mc, accept, ovf, toolong;

    if (!(eth.ctrl & 0x01))
        return;                                         /* the receiver is off : the frame is skipped */
    if (nb >= 6) {                                      /* destination filter on the first six bytes */
        for (i = 0; i < 6; i++) {
            if (f[i] != eth.mac[i])
                own = 0;
            if (f[i] != 0xFF)
                bc = 0;
        }
        mc = f[0] & 1;
        accept = (eth.ctrl & 0x10) || own;
        if (bc && (eth.ctrl & 0x04))
            accept = 1;
        if (!bc && mc && (eth.ctrl & 0x08))
            accept = 1;
        if (!accept)
            return;                                     /* refused by the filter : not counted */
    }
    else {
        count (C_RX_LEN);
        return;
    }
    toolong = nb > MAXF;
    ovf = (eth.wc - eth.rb) + (toolong ? MAXF : nb) > RX_SIZE;  /* the CRC goes in the buffer while it arrives */
    if (ovf) {
        count (C_RX_DROP);
        eth.int_st |= EV_DROP;
    }
    else if (nb < 64 || toolong)
        count (C_RX_LEN);
    else if ((uint16) (eth.rdw - eth.rdr) >= RXD_N) {
        count (C_RX_DROP);
        eth.int_st |= EV_DROP;
    }
    else {
        for (i = 0; i < l; i++)
            eth.rxmem[(eth.wc + i) % RX_SIZE] = f[i];
        eth.rxdesc[eth.rdw % RXD_N] = (uint16) ((own << 13) | ((mc && !bc) << 12) | (bc << 11) | (l & 0x7FF));
        eth.rdw++;
        eth.wc += l;
        count (C_RX_OK);
        eth.int_st |= EV_RX;
    }
    eth_irq ();
}

/* Starts the next frame on the wire if there is one */
static void tx_start (void)
{
    uint32 l, n;

    if (eth.tx_busy || !(eth.ctrl & 0x02) || eth.tdw == eth.tdr)
        return;
    l = eth.txdesc[eth.tdr % TXD_N];
    n = 8 + (l < 60 ? 60 : l) + 4 + 12;
    eth.tx_busy = 1;
    sim_activate (&TXU, cycles ((double) n * byte_ns ()));
}

/* End of a frame on the wire (gap included) */
static t_stat tx_svc (UNIT *uptr)
{
    uint8 f[ETH_FRAME_SIZE];
    uint32 l = eth.txdesc[eth.tdr % TXD_N], n = l < 60 ? 60 : l, i;

    for (i = 0; i < n; i++)
        f[i] = i < l ? eth.txmem[(eth.txr + i) % TX_SIZE] : 0;
    eth.txr += l;
    eth.tdr++;
    eth.tx_busy = 0;
    count (C_TX_OK);
    if (eth.tdw == eth.tdr)
        eth.int_st |= EV_TX;
    if (loop)
        receive (f, n);
    else if (attached) {
        ETH_PACK p;

        memset (&p, 0, sizeof (p));
        memcpy (p.msg, f, n);
        p.len = n;
        eth_write (&net, &p, NULL);
    }
    eth_irq ();
    tx_start ();
    return SCPE_OK;
}

/* End of a management access : the PHY answers at every address */
static t_stat md_svc (UNIT *uptr)
{
    uint8 reg = eth.md_reg & 31;

    if (eth.md_ctl & 0x20) {
        eth.phy[reg] = eth.md_data;
        if (reg == 0)
            eth.phy[0] &= 0x7FFF;                       /* the reset bit clears itself */
    }
    else
        eth.md_data = eth.phy[reg];
    eth.md_busy = 0;
    eth.int_st |= EV_MDIO;
    eth_irq ();
    return SCPE_OK;
}

/* The network : one frame each time, then the time it takes on the wire */
static t_stat net_svc (UNIT *uptr)
{
    double wait = 20000.0;                              /* nothing : look again in 20 us */

    if (!attached)
        return SCPE_OK;
    if (eth_read (&net, &rx_pack, NULL) && rx_pack.len > 0) {
        uint8 f[ETH_FRAME_SIZE];
        uint32 l = rx_pack.len, i;

        if (l > ETH_FRAME_SIZE)
            l = ETH_FRAME_SIZE;
        for (i = 0; i < l; i++)
            f[i] = rx_pack.msg[i];
        for (; i < 60; i++)
            f[i] = 0;
        if (l < 60)
            l = 60;
        receive (f, l);
        wait = (double) (8 + l + 4 + 12) * byte_ns ();
    }
    sim_activate (uptr, cycles (wait));
    return SCPE_OK;
}

static void net_filter (void)
{
    ETH_MAC a[2];

    if (!attached)
        return;
    memcpy (a[0], eth.mac, 6);
    memset (a[1], 0xFF, 6);
    eth_filter (&net, 2, a, (eth.ctrl & 0x08) != 0, (eth.ctrl & 0x10) != 0);
}

/* RESET of CTRL : everything back to the state after reset, except CTRL, INT_EN and MAC_ADDR */
static void soft_reset (void)
{
    sim_cancel (&TXU);
    sim_cancel (&MDU);
    eth.int_st = 0;
    eth.tx_err = 0;
    memset (eth.cnt, 0, sizeof (eth.cnt));
    eth.rb = eth.rrp = eth.wc = 0;
    eth.rdw = eth.rdr = 0;
    eth.txw = eth.txc = eth.txr = 0;
    eth.tdw = eth.tdr = 0;
    eth.tx_busy = 0;
    eth.md_busy = 0;
    eth_irq ();
}

static uint8 hi (uint32 v)
{
    return (uint8) (v >> 8);
}

static int eth_rd (void *ctx, uint32 off, uint8 *val)
{
    uint16 n = (uint16) (eth.rdw - eth.rdr);
    uint16 desc = n ? eth.rxdesc[eth.rdr % RXD_N] : 0;
    uint32 freeb = TX_SIZE - (eth.txw - eth.txr);
    uint8 v = 0;

    switch (off & 0x3F) {
    case 0x00:
        v = eth.ctrl & 0x3F;
        break;
    case 0x01:
        v = (uint8) ((n ? 0x01 : 0) | (eth.tdw == eth.tdr ? 0x02 : 0) | (eth.tx_err ? 0x04 : 0) | (eth.md_busy ? 0x10 : 0));
        eth.tx_err = 0;
        break;
    case 0x02:
        v = eth.int_en;
        break;
    case 0x03:
        v = eth.int_st;
        break;
    case 0x04: case 0x05: case 0x06: case 0x07: case 0x08: case 0x09:
        v = eth.mac[off - 4];
        break;
    case 0x10:
        v = eth.rxmem[eth.rrp % RX_SIZE];
        if (n)
            eth.rrp++;
        break;
    case 0x11:
        v = (uint8) ((desc >> 11) & 7);
        break;
    case 0x12:
        v = (uint8) ((desc >> 8) & 7);
        eth.hold = (uint8) desc;
        break;
    case 0x15:
        v = n > 255 ? 0xFF : (uint8) n;
        break;
    case 0x1A:
        v = hi (freeb);
        eth.hold = (uint8) freeb;
        break;
    case 0x20: case 0x22: case 0x24: case 0x26: case 0x28:
        v = hi (eth.cnt[(off - 0x20) >> 1]);
        eth.hold = (uint8) eth.cnt[(off - 0x20) >> 1];
        break;
    case 0x13: case 0x1B: case 0x21: case 0x23: case 0x25: case 0x27: case 0x29: case 0x33:
        v = eth.hold;
        break;
    case 0x30:
        v = (uint8) ((eth.md_busy ? 0x80 : 0) | ((eth.md_ctl & 0x20) << 1) | (eth.md_ctl & 0x1F));
        break;
    case 0x31:
        v = eth.md_reg;
        break;
    case 0x32:
        v = hi (eth.md_data);
        eth.hold = (uint8) eth.md_data;
        break;
    default:
        break;
    }
    *val = v;
    return 0;
}

static int eth_wr (void *ctx, uint32 off, uint8 val)
{
    uint16 n = (uint16) (eth.rdw - eth.rdr);

    switch (off & 0x3F) {
    case 0x00:
        eth.ctrl = val & 0x3F;                          /* PAUSE_EN : no PAUSE option */
        if (val & 0x80)
            soft_reset ();
        net_filter ();
        tx_start ();
        break;
    case 0x02:
        eth.int_en = val & 0x0F;
        eth_irq ();
        break;
    case 0x03:
        eth.int_st &= (uint8) ~val;
        eth_irq ();
        break;
    case 0x04: case 0x05: case 0x06: case 0x07: case 0x08: case 0x09:
        eth.mac[off - 4] = val;
        net_filter ();
        break;
    case 0x14:
        if ((val & 1) && n) {                           /* NEXT : the frame at the head is dropped, read or not */
            eth.rb += eth.rxdesc[eth.rdr % RXD_N] & 0x7FF;
            eth.rrp = eth.rb;
            eth.rdr++;
        }
        break;
    case 0x18:
        if (eth.txw - eth.txr < TX_SIZE) {
            eth.txmem[eth.txw % TX_SIZE] = val;
            eth.txw++;
        }
        else
            eth.tx_err = 1;
        break;
    case 0x1C:
        eth.tx_len = (eth.tx_len & 0x00FF) | ((uint32) val << 8);
        break;
    case 0x1D:
        eth.tx_len = (eth.tx_len & 0xFF00) | val;
        break;
    case 0x1E:
        if (val & 1) {                                  /* GO : the frame is the TX_LEN first bytes written since the last */
            if (eth.tx_len < 14 || eth.tx_len > MAXF_TX || eth.tx_len > eth.txw - eth.txc ||
                (uint16) (eth.tdw - eth.tdr) >= TXD_N) {
                eth.tx_err = 1;
                eth.txw = eth.txc;
            }
            else {
                eth.txdesc[eth.tdw % TXD_N] = (uint16) (eth.tx_len & 0x7FF);
                eth.tdw++;
                eth.txc += eth.tx_len;
                eth.txw = eth.txc;
                tx_start ();
            }
        }
        break;
    case 0x30:
        if (!eth.md_busy) {
            eth.md_ctl = (uint8) (((val >> 1) & 0x20) | (val & 0x1F));
            if (val & 0x80) {
                eth.md_busy = 1;
                sim_activate (&MDU, cycles (25800.0));
            }
        }
        break;
    case 0x31:
        if (!eth.md_busy)
            eth.md_reg = val & 0x1F;
        break;
    case 0x32:
        if (!eth.md_busy)
            eth.md_data = (uint16) ((eth.md_data & 0x00FF) | ((uint16) val << 8));
        break;
    case 0x33:
        if (!eth.md_busy)
            eth.md_data = (uint16) ((eth.md_data & 0xFF00) | val);
        break;
    default:
        break;
    }
    return 0;
}

static t_stat eth_reset (DEVICE *dptr)
{
    sim_cancel (&TXU);
    sim_cancel (&MDU);
    memset (&eth, 0, sizeof (eth));
    phy_reset ();
    eth_irq ();
    m63f09_io_register (ETH_BASE, 64, eth_rd, eth_wr, NULL, &eth_dev);
    if (attached)
        sim_activate (&NETU, cycles (20000.0));
    return SCPE_OK;
}

/* SCP ----------------------------------------------------------------------------------------------------------- */

static t_stat eth_attach (UNIT *uptr, CONST char *cptr)
{
    t_stat r;
    char *tptr;

    if (uptr != &NETU)
        return SCPE_NOATT;
    tptr = (char *) malloc (strlen (cptr) + 1);
    if (tptr == NULL)
        return SCPE_MEM;
    strcpy (tptr, cptr);
    r = eth_open (&net, cptr, &eth_dev, 0);
    if (r != SCPE_OK) {
        free (tptr);
        return r;
    }
    uptr->filename = tptr;
    uptr->flags |= UNIT_ATT;
    attached = 1;
    loop = 0;
    net_filter ();
    sim_activate (uptr, cycles (20000.0));
    return SCPE_OK;
}

static t_stat eth_detach (UNIT *uptr)
{
    if (uptr != &NETU || !(uptr->flags & UNIT_ATT))
        return SCPE_OK;
    sim_cancel (uptr);
    eth_close (&net);
    attached = 0;
    free (uptr->filename);
    uptr->filename = NULL;
    uptr->flags &= ~UNIT_ATT;
    return SCPE_OK;
}

static t_stat set_loop (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    if (val && attached)
        return sim_messagef (SCPE_ARG, "Detach ETH first\n");
    loop = val;
    return SCPE_OK;
}

static t_stat show_wire (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "%s", loop ? "loopback" : attached ? "network" : "nothing behind the PHY");
    fputc ('\n', st);
    return SCPE_OK;
}

static t_stat eth_help_attach (FILE *st, DEVICE *dptr, UNIT *uptr, int32 flag, const char *cptr)
{
    return eth_attach_help (st, dptr, uptr, flag, cptr);
}

UNIT eth_unit[3] = {
    { UDATA (&net_svc, UNIT_ATTABLE | UNIT_IDLE, 0) },
    { UDATA (&tx_svc, 0, 0) },
    { UDATA (&md_svc, 0, 0) }
};

REG eth_reg[] = {
    { HRDATAD (CTRL, eth.ctrl, 8, "control : SPEED10 (5), PROMISC (4), ALLMULTI (3), BCAST (2), TX_EN (1), RX_EN (0)") },
    { HRDATAD (INTEN, eth.int_en, 4, "interrupt enable : MDIO (3), drop (2), transmission finished (1), frame received (0)") },
    { HRDATAD (INTST, eth.int_st, 4, "interrupt status") },
    { BRDATAD (MAC, eth.mac, 16, 8, 6, "own address") },
    { BRDATAD (CNT, eth.cnt, 16, 16, 5, "counters RX_OK, RX_DROP, RX_CRC, RX_LEN, TX_OK") },
    { HRDATAD (RB, eth.rb, 32, "start of the received frame at the head") },
    { HRDATAD (RRP, eth.rrp, 32, "read pointer of RX_DATA") },
    { HRDATAD (WC, eth.wc, 32, "end of the received frames") },
    { HRDATAD (RDW, eth.rdw, 16, "receive descriptors written") },
    { HRDATAD (RDR, eth.rdr, 16, "receive descriptors read") },
    { HRDATAD (TXW, eth.txw, 32, "write pointer of TX_DATA") },
    { HRDATAD (TXC, eth.txc, 32, "end of the frames given to the transmitter") },
    { HRDATAD (TXR, eth.txr, 32, "end of the frames sent") },
    { HRDATAD (TDW, eth.tdw, 16, "transmit descriptors written") },
    { HRDATAD (TDR, eth.tdr, 16, "transmit descriptors sent") },
    { HRDATAD (TXLEN, eth.tx_len, 16, "TX_LEN") },
    { FLDATAD (TXERR, eth.tx_err, 0, "TX_ERR of STATUS") },
    { HRDATAD (MDCTL, eth.md_ctl, 6, "management : write (5), PHY address (4-0)") },
    { HRDATAD (MDREG, eth.md_reg, 5, "management : register") },
    { HRDATAD (MDDATA, eth.md_data, 16, "management : data") },
    { FLDATAD (MDBUSY, eth.md_busy, 0, "management access in progress") },
    { BRDATAD (PHY, eth.phy, 16, 16, 32, "registers of the PHY") },
    { NULL }
};

MTAB eth_mod[] = {
    { MTAB_XTD | MTAB_VDV, 1, NULL, "LOOP", &set_loop, NULL, NULL, "Each frame sent is received again (as soc63f09 --eth-loop)" },
    { MTAB_XTD | MTAB_VDV, 0, NULL, "NOLOOP", &set_loop, NULL, NULL, "Nothing behind the PHY, or the attached network" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "WIRE", NULL, NULL, &show_wire, NULL, "What is behind the PHY" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "ETH", NULL, NULL, &eth_show, NULL, "Network devices of the host" },
    { 0 }
};

DEVICE eth_dev = {
    "ETH", eth_unit, eth_reg, eth_mod,
    3, 16, 8, 1, 16, 8,
    NULL, NULL, &eth_reset, NULL, &eth_attach, &eth_detach,
    NULL, DEV_ETHER, 0, NULL, NULL, NULL, NULL, &eth_help_attach, NULL, NULL
};
