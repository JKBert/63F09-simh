/* m63f09_acia.c: ACIA 63F50 (two serial lines)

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

   Model of ACIA_63F50 (63F50.vhd): a 6850-compatible serial line with a 16-bit divisor of SYSCLK (24 MHz) instead of the external baud
   generator.  Four bytes each: ACIA0 at $FFFEE000, ACIA1 at $FFFEE004.
     +0 read  status   bit 0 RDRF (receive data ready), bit 1 TDRE (transmit data register empty, the CTS input is assumed asserted),
                       bit 5 overrun, bit 7 IRQ flag ; bits 2, 3 and 4 read 0
     +0 write control  bits 1-0 baud divide (00 /1, 01 /16, 10 /64, 11 master reset), bits 4-2 word format, bits 6-5 transmit control,
                       bit 7 receive interrupt enable
     +1 read  received byte (clears RDRF) ; +1 write byte to send
     +2 / +3  divisor high / low byte (reads $FFFF at the start, kept by a master reset)
   Bit time = (D + 1) x N / SYSCLK, N = 1, 16 or 64 ; one character = 10 bits.  The time is counted in cycles of the core clock (SET CPU FREQ).
   The transmitter is double buffered as on the RTL (measured with a polling program on soc63f09): a byte written while the shifter is free
   enters it half a bit time later (TDRE low until then) ; a byte written while a character is being sent enters it when that character
   ends.  ACIA0 is the console: the bytes sent go to the SCP console, the keyboard is polled to fill the receiver.  ACIA1 goes to
   the debug master 63F99 of the companion (m63f09_comp.c ; without the companion a character sent is lost) while LINK_CTRL bit 2 of the AMC is 0 (after the
   reset), to its outside port when it is 1 ; the outside port is not connected unless attached.  ATTACH ACIA0 port, ATTACH ACIA1
   port (the outside port) : the line goes to a telnet connection on that TCP port instead (a terminal
   connects with telnet localhost port ; SHOW ACIAn CONNECTIONS, STATISTICS) ; ACIA0 then leaves the console to SCP (the keys typed
   at the console go nowhere, Ctrl-E still works), DETACH comes back to the console.  The characters keep the rate of the
   programmed baud rate in both directions ; a character sent with nobody connected is lost, as on an unplugged line.
   FIFO extension (XSEL = A(3) for the ACIA0, A(4) for the ACIA1, SoC.vhd) : eight registers at $FFFEE008 and $FFFEE010.  FCTL (FEN,
   AFE, TOEN, RXFL, TXFL), RXTRIG, TXTRIG, RTSMARK, RXLEVEL, TXLEVEL, FSTAT.  With FEN = 1, two FIFOs of 32 characters ; with AFE,
   RTS_n raised at RTSMARK characters holds the input (CTS_n is always asserted here).  The time-out (four character times) is seen at
   the next poll of the input.
   The interrupt output is wired to the core: ACIA0 to EIRQ23, ACIA1 to EIRQ22 (SoC.vhd), a level.
   Not reproduced: the exact phase of the baud clock (the wait for TDRE after a write is 0 to 1 bit time on the RTL, half a bit here), and the
   absolute time scale, which was not calibrated against the RTL.
*/

#include <string.h>
#include <unistd.h>
#include <poll.h>
#include "m63f09_defs.h"
#include "sim_tmxr.h"

extern DEVICE acia0_dev, acia1_dev;
extern UNIT acia0_units[2], acia1_units[2];

/* One telnet line per ACIA (ATTACH ACIAn port) */
static TMLN acia_ldsc[2];
static TMXR acia_desc[2] = { { 1, 0, 0, &acia_ldsc[0] }, { 1, 0, 0, &acia_ldsc[1] } };

static int telnet (int line)
{
    UNIT *u = line ? &acia1_units[0] : &acia0_units[0];

    return (u->flags & UNIT_ATT) != 0;
}

#define ACIA_RDRF   0x01
#define ACIA_TDRE   0x02
#define ACIA_OVRN   0x20
#define ACIA_IRQ    0x80

typedef struct {
    uint8  ctrl;
    uint8  rx[32], rxh, rxn;                            /* the receive FIFO ; one place without FEN */
    uint8  tx[32], txh, txn;                            /* the data register, or the transmit FIFO, not yet in the shifter */
    uint8  last;                                        /* what a read of an empty receiver gives */
    uint8  fctl, rxtrig, txtrig, rtsmark, rts;          /* the extension ; rts : RTS_n raised by AFE */
    double rxtime;                                      /* arrival of the last character */
    uint8  shifting;                                    /* the shift register is sending a character */
    uint16 div;
    uint8  overrun;
} acia_t;

static acia_t acia[2];

/* One bit, and one character (10 bits), in cycles of the core clock */
static int32 bit_cycles (const acia_t *a)
{
    t_uint64 n = ((a->ctrl & 3) == 0) ? 1 : ((a->ctrl & 3) == 1) ? 16 : 64;
    t_uint64 c = ((t_uint64) a->div + 1) * n * m63f09_cpu_hz / M63_SYSCLK_HZ;

    return (int32) (c < 1 ? 1 : c > 0x03FFFFFF ? 0x03FFFFFF : c);
}

#define F_FEN   0x01
#define F_AFE   0x02
#define F_TOEN  0x04

static int depth (const acia_t *a)
{
    return (a->fctl & F_FEN) ? 32 : 1;
}

static int rx_level_reached (const acia_t *a)
{
    int trig = (a->fctl & F_FEN) && a->rxtrig ? a->rxtrig : 1;

    return a->rxn >= trig;
}

static int rx_timed_out (const acia_t *a)
{
    return (a->fctl & (F_FEN | F_TOEN)) == (F_FEN | F_TOEN) && a->rxn
           && sim_gtime () - a->rxtime >= 40.0 * bit_cycles (a);
}

static int tx_level_reached (const acia_t *a)
{
    return (a->fctl & F_FEN) ? a->txn <= a->txtrig : !a->txn;
}

static void rts_update (acia_t *a)
{
    if ((a->fctl & (F_FEN | F_AFE)) != (F_FEN | F_AFE))
        a->rts = 0;
    else if (a->rxn >= a->rtsmark)
        a->rts = 1;
    else if (a->rxn + 8 <= a->rtsmark)
        a->rts = 0;
}

static void rx_push (acia_t *a, uint8 c)
{
    if (a->rxn == depth (a)) {                          /* the oldest one is lost */
        a->overrun = 1;
        a->rxh = (a->rxh + 1) & 31;
        a->rxn--;
    }
    a->rx[(a->rxh + a->rxn) & 31] = c;
    a->rxn++;
    a->rxtime = sim_gtime ();
    rts_update (a);
}

static uint8 rx_pop (acia_t *a)
{
    if (a->rxn) {
        a->last = a->rx[a->rxh];
        a->rxh = (a->rxh + 1) & 31;
        a->rxn--;
        rts_update (a);
    }
    a->overrun = 0;
    return a->last;
}

static uint8 acia_status (const acia_t *a)
{
    uint8 st = 0;

    if (a->rxn) st |= ACIA_RDRF;
    if (a->txn < depth (a)) st |= ACIA_TDRE;
    if (a->overrun) st |= ACIA_OVRN;
    if (((a->ctrl & 0x80) && (rx_level_reached (a) || rx_timed_out (a)))
        || (((a->ctrl & 0x60) == 0x20) && tx_level_reached (a)))
        st |= ACIA_IRQ;
    return st;
}

/* The interrupt output of ACIA0 is EIRQ23 and the one of ACIA1 EIRQ22 (SoC.vhd), active while the IRQ flag of the status register is set
   ((RxIE and RxRdy) or (TxIE and TxRdy)): a level, updated at each change of the state of the line. */
static void acia_irq (const acia_t *a)
{
    int line = (a == &acia[1]);

    m63f09_irq (M63_LINE_EIRQ + 23 - line, (acia_status (a) & ACIA_IRQ) != 0);
}

static int acia_rd (void *ctx, uint32 off, uint8 *val)
{
    acia_t *a = (acia_t *) ctx;

    switch (off & 3) {
        case 0:  *val = acia_status (a); break;
        case 1:  *val = rx_pop (a); break;
        case 2:  *val = (uint8) (a->div >> 8); break;
        default: *val = (uint8) a->div; break;
    }
    acia_irq (a);
    return 0;
}

static int acia_wr (void *ctx, uint32 off, uint8 val)
{
    acia_t *a = (acia_t *) ctx;
    DEVICE *d = (a == &acia[1]) ? &acia1_dev : &acia0_dev;

    switch (off & 3) {
        case 0:
            if ((val & 3) == 3) {                       /* master reset: the divisor is not touched */
                a->ctrl = 0;
                a->rxn = 0;
                a->txn = 0;
                a->rts = 0;
                a->shifting = 0;
                a->overrun = 0;
                sim_cancel (&d->units[0]);
            } else
                a->ctrl = val;
            break;
        case 1:
            if (a->txn == depth (a))
                a->txn--;                               /* replaces the one that waits (the last) */
            a->tx[(a->txh + a->txn) & 31] = val;
            a->txn++;
            if (!a->shifting)
                sim_activate_abs (&d->units[0], bit_cycles (a) / 2 + 1);
            break;
        case 2:
            a->div = (uint16) ((a->div & 0x00FF) | ((uint16) val << 8));
            break;
        default:
            a->div = (uint16) ((a->div & 0xFF00) | val);
            break;
    }
    acia_irq (a);
    return 0;
}

/* The FIFO registers */
static int fifo_rd (void *ctx, uint32 off, uint8 *val)
{
    acia_t *a = (acia_t *) ctx;

    switch (off & 7) {
        case 0:  *val = a->fctl; break;
        case 1:  *val = a->rxtrig; break;
        case 2:  *val = a->txtrig; break;
        case 3:  *val = a->rtsmark; break;
        case 4:  *val = a->rxn; break;
        case 5:  *val = a->txn; break;
        case 6:
            *val = (uint8) ((rx_level_reached (a) ? 0x01 : 0) | (rx_timed_out (a) ? 0x02 : 0) | (tx_level_reached (a) ? 0x04 : 0)
                            | (!a->txn && !a->shifting ? 0x08 : 0) | (a->rxn == depth (a) ? 0x10 : 0)
                            | (a->txn == depth (a) ? 0x20 : 0) | (a->rts ? 0x40 : 0));
            break;
        default: *val = 0; break;
    }
    return 0;
}

static int fifo_wr (void *ctx, uint32 off, uint8 val)
{
    acia_t *a = (acia_t *) ctx;

    switch (off & 7) {
        case 0:
            if ((val ^ a->fctl) & F_FEN) {              /* the circuit is idle : both sides start empty */
                a->rxn = 0;
                a->txn = 0;
            }
            a->fctl = val & (F_FEN | F_AFE | F_TOEN);
            if (val & 0x08)
                a->rxn = 0;
            if (val & 0x10)
                a->txn = 0;
            break;
        case 1:  a->rxtrig = val & 63; break;
        case 2:  a->txtrig = val & 63; break;
        case 3:  a->rtsmark = val & 63; break;
        default: break;
    }
    rts_update (a);
    acia_irq (a);
    return 0;
}

/* Unit 0 is the transmitter: it moves the data register to the shift register and ends the character.  Unit 1 polls the input :
   the console keyboard (ACIA0) or the telnet connection (ACIA0 or ACIA1 attached). */
#define KBD_POLL_CYCLES 200000

static void tx_start (acia_t *a, int line, UNIT *uptr)
{
    uint8 txd = a->tx[a->txh];

    a->txh = (a->txh + 1) & 31;                         /* a place is free again */
    a->txn--;
    a->shifting = 1;
    acia_irq (a);
    if (telnet (line) && (line == 0 || m63f09_acia1_ext ())) {
        tmxr_putc_ln (&acia_ldsc[line], txd);       /* lost when nobody is connected */
        tmxr_poll_tx (&acia_desc[line]);
    }
    else if (line == 0)
        sim_putchar (txd);
    else if (!m63f09_acia1_ext ()) {                    /* to the debug master of the companion */
        uint32 n = ((a->ctrl & 3) == 0) ? 1 : ((a->ctrl & 3) == 1) ? 16 : 64;

        m63f09_comp_dbg_rx (txd, M63_SYSCLK_HZ / (((uint32) a->div + 1) * n));
        if (m63f09_comp_dbg_pending ())
            sim_activate_abs (&acia1_units[1], 20 * bit_cycles (a));
    }
    sim_activate_abs (uptr, 10 * bit_cycles (a));
}

static t_stat acia_tx_svc (UNIT *uptr)
{
    int line = (uptr == &acia1_units[0]);
    acia_t *a = &acia[line];

    if (a->shifting)                                    /* the character has been sent */
        a->shifting = 0;
    if (a->txn)                                         /* a byte is waiting: it enters the shift register */
        tx_start (a, line, uptr);
    return SCPE_OK;
}

/* SCP polls the console only when stdin is a terminal (sim_poll_kbd), so a pipe or a file on stdin gets nothing.  The characters of
   such a stdin go to the receiver here (the SEND command of SCP keeps working, it goes through sim_poll_kbd).  poll() first, so that
   an empty pipe never blocks the simulation ; the end of the input is remembered. */
static int stdin_char (void)
{
    static int eof = 0;
    struct pollfd p;
    unsigned char ch;

    if (eof || sim_ttisatty ())
        return -1;
    p.fd = 0;
    p.events = POLLIN;
    p.revents = 0;
    if (poll (&p, 1, 0) <= 0)
        return -1;
    if (read (0, &ch, 1) != 1) {
        eof = 1;
        return -1;
    }
    return ch;
}

static t_stat acia_kbd_svc (UNIT *uptr)
{
    int line = (uptr == &acia1_units[1]);
    acia_t *a = &acia[line];
    t_stat c = SCPE_OK;
    int32 next = KBD_POLL_CYCLES;

    if (line == 0) {                                    /* the console : always polled (Ctrl-E, SET PS2 CONSOLE) */
        c = sim_poll_kbd ();
        if (c < SCPE_KFLAG && c != SCPE_STOP && a->rxn < depth (a) && !a->rts && !telnet (0)) {  /* the pipe waits for the receiver */
            int ch = stdin_char ();

            if (ch >= 0)
                c = (t_stat) ch | SCPE_KFLAG;
        }
        if (c >= SCPE_KFLAG && m63f09_ps2_console) {   /* SET PS2 CONSOLE : the keys go to the PS/2 keyboard */
            m63f09_ps2_key ((int) (c & 0xFF));
            c = SCPE_OK;
        }
        if (c >= SCPE_KFLAG && telnet (0))             /* ACIA0 on telnet : the keys of the console go nowhere */
            c = SCPE_OK;
        if (c == SCPE_STOP)
            return c;
    }
    if (telnet (line)) {
        TMXR *mp = &acia_desc[line];

        if (tmxr_poll_conn (mp) >= 0)
            acia_ldsc[line].rcve = 1;
        tmxr_poll_rx (mp);
        tmxr_poll_tx (mp);
        if (line == 1 && !m63f09_acia1_ext ()) {        /* the ACIA1 listens to the companion : the outside port is lost */
            while (tmxr_getc_ln (&acia_ldsc[line]) & TMXR_VALID)
                ;
        }
        else if (a->rxn < depth (a) && !a->rts) {                         /* a character is taken when the receiver is empty : the others wait */
            int32 t = tmxr_getc_ln (&acia_ldsc[line]);

            if (t & TMXR_VALID)
                c = (t_stat) (t & 0xFF) | SCPE_KFLAG;
        }
    }
    if (line == 1 && !m63f09_acia1_ext () && a->rxn < depth (a) && !a->rts) {    /* the response of the debug master (held by RTS_n) */
        int ch = m63f09_comp_dbg_tx ();

        if (ch >= 0)
            c = (t_stat) ch | SCPE_KFLAG;
    }
    if (c >= SCPE_KFLAG && m63f09_sleep_event (line ? 0x08 : 0x10)) {
        sim_activate (uptr, next);                      /* SLEEP of mode 2 or 3: the ACIA has no clock, the character is lost */
        return SCPE_OK;
    }
    if (c >= SCPE_KFLAG) {
        rx_push (a, (uint8) (c & 0xFF));
        acia_irq (a);
        next = 10 * bit_cycles (a);                     /* the next character cannot come before the end of this one */
        if (next < KBD_POLL_CYCLES)
            next = KBD_POLL_CYCLES;
    }
    if (a->fctl & F_TOEN)
        acia_irq (a);                                   /* the time-out */
    if (line == 1 && !m63f09_acia1_ext () && m63f09_comp_dbg_pending ())
        next = 10 * bit_cycles (a);
    sim_activate (uptr, next);
    return SCPE_OK;
}

static t_stat acia_attach (UNIT *uptr, CONST char *cptr)
{
    int line = (uptr == &acia1_units[0]);
    t_stat r = tmxr_attach (&acia_desc[line], uptr, cptr);

    if (r == SCPE_OK)
        sim_printf ("ACIA%d: telnet on port %s\n", line, cptr);
    return r;
}

static t_stat acia_detach (UNIT *uptr)
{
    int line = (uptr == &acia1_units[0]);

    return tmxr_detach (&acia_desc[line], uptr);
}

static t_stat acia_reset (DEVICE *dptr)
{
    int line = (dptr == &acia1_dev);
    acia_t *a = &acia[line];

    memset (a, 0, sizeof (*a));
    a->div = 0xFFFF;
    a->rxtrig = 1;
    a->rtsmark = 24;
    m63f09_irq (M63_LINE_EIRQ + 23 - line, 0);
    m63f09_io_register (line ? 0xFFFFEE004ULL : 0xFFFFEE000ULL, 4, acia_rd, acia_wr, a, line ? &acia1_dev : &acia0_dev);
    m63f09_io_register (line ? 0xFFFFEE010ULL : 0xFFFFEE008ULL, 8, fifo_rd, fifo_wr, a, line ? &acia1_dev : &acia0_dev);
    sim_cancel (&dptr->units[0]);
    sim_cancel (&dptr->units[1]);
    sim_activate_abs (&dptr->units[1], KBD_POLL_CYCLES);
    return SCPE_OK;
}

UNIT acia0_units[2] = { { UDATA (&acia_tx_svc, UNIT_ATTABLE, 0) }, { UDATA (&acia_kbd_svc, 0, 0) } };
UNIT acia1_units[2] = { { UDATA (&acia_tx_svc, UNIT_ATTABLE, 0) }, { UDATA (&acia_kbd_svc, 0, 0) } };

MTAB acia0_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, "CONNECTIONS", NULL, NULL, &tmxr_show_cstat, (void *) &acia_desc[0],
      "The telnet connection (ATTACH ACIA0 port)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "STATISTICS", NULL, NULL, &tmxr_show_cstat, (void *) &acia_desc[0],
      "Statistics of the telnet connection" },
    { MTAB_XTD | MTAB_VDV, 0, NULL, "DISCONNECT", &tmxr_dscln, NULL, (void *) &acia_desc[0], "Close the telnet connection" },
    { 0 }
};
MTAB acia1_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, "CONNECTIONS", NULL, NULL, &tmxr_show_cstat, (void *) &acia_desc[1],
      "The telnet connection (ATTACH ACIA1 port)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "STATISTICS", NULL, NULL, &tmxr_show_cstat, (void *) &acia_desc[1],
      "Statistics of the telnet connection" },
    { MTAB_XTD | MTAB_VDV, 0, NULL, "DISCONNECT", &tmxr_dscln, NULL, (void *) &acia_desc[1], "Close the telnet connection" },
    { 0 }
};

REG acia0_reg[] = {
    { HRDATAD (CTRL, acia[0].ctrl, 8, "control register") },
    { HRDATAD (DIV, acia[0].div, 16, "divisor of SYSCLK") },
    { HRDATAD (RX, acia[0].rx, 8, "received byte") },
    { HRDATAD (RXLEVEL, acia[0].rxn, 6, "characters received and not read") },
    { HRDATAD (TXLEVEL, acia[0].txn, 6, "characters waiting to be sent") },
    { FLDATAD (SHIFTING, acia[0].shifting, 0, "shift register busy") },
    { NULL }
};
REG acia1_reg[] = {
    { HRDATAD (CTRL, acia[1].ctrl, 8, "control register") },
    { HRDATAD (DIV, acia[1].div, 16, "divisor of SYSCLK") },
    { HRDATAD (RX, acia[1].rx, 8, "received byte") },
    { HRDATAD (RXLEVEL, acia[1].rxn, 6, "characters received and not read") },
    { HRDATAD (TXLEVEL, acia[1].txn, 6, "characters waiting to be sent") },
    { FLDATAD (SHIFTING, acia[1].shifting, 0, "shift register busy") },
    { NULL }
};

DEVICE acia0_dev = {
    "ACIA0", acia0_units, acia0_reg, acia0_mod, 2, 16, 4, 1, 16, 8,
    NULL, NULL, &acia_reset, NULL, &acia_attach, &acia_detach, NULL, DEV_MUX, 0, NULL, NULL, NULL, NULL, &tmxr_attach_help,
    (void *) &acia_desc[0], NULL
};
DEVICE acia1_dev = {
    "ACIA1", acia1_units, acia1_reg, acia1_mod, 2, 16, 4, 1, 16, 8,
    NULL, NULL, &acia_reset, NULL, &acia_attach, &acia_detach, NULL, DEV_MUX, 0, NULL, NULL, NULL, NULL, &tmxr_attach_help,
    (void *) &acia_desc[1], NULL
};
