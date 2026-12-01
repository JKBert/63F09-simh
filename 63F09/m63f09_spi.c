/* m63f09_spi.c: SPI 63F52 of the 63F09 SoC (master) and its slaves : MRAM Everspin MR25H256A, RTC Epson RX4111CE, test slave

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

   Source: 63F52.vhd and the chapter "Le SPI 63F52" of the manual.  SPI0 at $FFFEC000, four bytes, interrupt EIRQ13.
     +0  read: received byte (clears DR) ; write: byte to send (clears TXE, starts a transfer ; a byte written while the previous
         one still waits replaces it) ; with DIV = 1 : MSB of the divisor D
     +1  read: 7 DR, 6 TXE, 5 RXIE, 4 TXIE, 3 CPOL, 2 CPHA, 1 SLV, 0 DIV ; write: bits 5-0 ; with DIV = 1 : LSB of D (a read or a
         write there clears DIV)
     +2, +3  select lines SS15-SS8, SS7-SS0 (active low, $FFFF after the reset)
   Interrupt : (DR and RXIE) or (TXE and TXIE).  A byte lasts (16 + CPHA) x (D + 1) + 2 periods of PERCLK (400 MHz, fixed) ; the
   transmit register is free again as soon as the engine takes its byte, so the next transfer follows without a gap.  A byte that
   arrives while DR is still set is kept and raises DR again once it has been cleared (the received register holds the newest).
   Slaves, each on a select line (low = selected) : SET SPI MRAM=n|NONE (default 1), RTC=n|NONE (default 2), ECHO=n|NONE (default
   none ; the test slave of soc63f09 --spi-slave, on SS0 there) ; these lines are proposals, the board does not exist.  The byte
   exchanged with the selected slave is decided when the transfer starts ; no slave selected : the master reads $FF (pulled up).
   Not modelled: the slave mode of the 63F52 (it needs an outside master : nothing happens), the modes of the slaves (CPOL and CPHA
   are not checked), the synchronisation delays.

   MRAM MR25H256A (32 KB) : WREN 06, WRDI 04, RDSR 05, WRSR 01, READ 03, WRITE 02 (two address bytes, the address rolls over at the
   top), SLEEP B9, WAKE AB (the only command accepted in sleep).  Status : 7 SRWD, 6-4 and 0 kept, 3-2 BP1 BP0, 1 WEL ; WEL is needed
   to write the memory or the status, BP protects the upper quarter / half / all ; with SRWD = 1 the status is written only when
   WP is high (SET SPI MRAMWP=0|1, 1 by default).  WEL survives a reset of the SoC (the MRAM is not powered off).  SET SPI
   MRAMFILE=path : the content, read now and written back at the end of each WRITE.
   RTC RX4111CE : the first byte is the mode (high nibble : 1-7 write bank 1-7, 9-F read bank 1-7) and the address (low nibble) ;
   the address auto-increments, cyclic in 0-F.  Bank 1 : 0-6 SEC MIN HOUR WEEK (one-hot) DAY MONTH YEAR in BCD (2000-2099), 7-9
   alarm, A-C timer counter, D extension, E flags (7 POR, 5 UF, 4 TF, 3 AF, 2 EVF, 1 VLF, 0 XST), F control (0 STOP) ; banks 4-7 :
   64 bytes of RAM ; the other registers keep what is written.  The clock is a real clock : one hour of the simulator is one hour
   of the host, whatever the speed of the simulation.  It is the local time of the host read at each access, shifted by an
   offset : 0 by default (SET SPI RTCHOST, the date and time of the day), the time written by the program, SET SPI
   RTCTIME=YYMMDDhhmmss (the clock starts there) or SET SPI RTCLOST (the backup battery was lost : VLF = 1, the clock starts at
   2000-01-01 00:00:00) ; the week is kept as an offset of days.  STOP = 1 freezes it, and it starts again from the values of the
   registers when STOP falls.  The chip enable of the RX4111CE is active high :
   the model is selected by its SS line at 0, which assumes an inverter on the board.
   Not modelled for the RTC : the alarm, the wake-up timer, the update interrupt, /INT, the time stamps, FOUT, the software reset
   of banks 5-6.
*/

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include "m63f09_defs.h"

#define SPI_BASE    0xFFFFEC000ULL
#define SPI_LINE    13
#define PERCLK_HZ   400000000.0
#define NONE        (-1)

static struct {
    uint8  ctrl;                                        /* bits 5-0 */
    uint16 div;
    uint16 cs;
    uint8  tx, rx;
    int    txe, dr, dr_ovr;
    int    tx_pending;                                  /* a byte is written and not yet taken */
    int    busy;
    uint8  cur_rx;                                      /* byte being received */
    uint32 bytes;
} spi;

static int line_mram = 1, line_rtc = 2, line_echo = NONE;

extern DEVICE spi_dev;
UNIT spi_unit;

/* Test slave (soc63f09 --spi-slave) ------------------------------------------------------------------------------ */

static uint8 echo_last = 0xA5;

static uint8 echo_xfer (uint8 mosi)
{
    uint8 r = echo_last;

    echo_last = mosi;
    return r;
}

/* MRAM ---------------------------------------------------------------------------------------------------------- */

#define MRAM_SIZE   0x8000

static struct {
    uint8 mem[MRAM_SIZE];
    uint8 status;
    int   wp;                                           /* level of the WP pin */
    int   sleep;
    int   n;                                            /* bytes of the selection */
    uint8 cmd;
    uint16 addr;
    int   dirty;
    char  path[CBUFSIZE];
} mram = { { 0 }, 0, 1 };

static void mram_save (void)
{
    FILE *f;

    if (!mram.path[0] || !mram.dirty)
        return;
    f = fopen (mram.path, "wb");
    if (f) {
        fwrite (mram.mem, 1, MRAM_SIZE, f);
        fclose (f);
    }
    mram.dirty = 0;
}

static int mram_protected (uint16 a)
{
    switch ((mram.status >> 2) & 3) {
    case 1: return a >= 0x6000;
    case 2: return a >= 0x4000;
    case 3: return 1;
    default: return 0;
    }
}

static void mram_select (int on)
{
    if (on) {
        mram.n = 0;
        return;
    }
    if (mram.n == 0)
        return;
    switch (mram.cmd) {                                 /* the commands without data act at the rise of CS */
    case 0x06: if (!mram.sleep && mram.n == 1) mram.status |= 0x02; break;
    case 0x04: if (!mram.sleep && mram.n == 1) mram.status &= (uint8) ~0x02; break;
    case 0xB9: if (mram.n == 1) mram.sleep = 1; break;
    case 0xAB: if (mram.n == 1) mram.sleep = 0; break;
    case 0x02: mram_save (); break;
    default: break;
    }
    mram.n = 0;
}

static uint8 mram_xfer (uint8 mosi)
{
    uint8 r = 0xFF;
    int k = mram.n++;

    if (k == 0) {
        mram.cmd = mosi;
        return r;
    }
    if (mram.sleep)
        return r;
    switch (mram.cmd) {
    case 0x05:                                          /* RDSR */
        r = mram.status;
        break;
    case 0x01:                                          /* WRSR */
        if (k == 1 && (mram.status & 0x02) && (!(mram.status & 0x80) || mram.wp))
            mram.status = (uint8) ((mram.status & 0x02) | (mosi & 0xFD));
        break;
    case 0x03:                                          /* READ */
    case 0x02:                                          /* WRITE */
        if (k == 1)
            mram.addr = (uint16) (mosi << 8);
        else if (k == 2)
            mram.addr = (uint16) ((mram.addr | mosi) & (MRAM_SIZE - 1));
        else {
            if (mram.cmd == 0x03)
                r = mram.mem[mram.addr];
            else if ((mram.status & 0x02) && !mram_protected (mram.addr)) {
                mram.mem[mram.addr] = mosi;
                mram.dirty = 1;
            }
            mram.addr = (uint16) ((mram.addr + 1) & (MRAM_SIZE - 1));
        }
        break;
    default:
        break;
    }
    return r;
}

/* RTC ----------------------------------------------------------------------------------------------------------- */

static struct {
    uint8  reg[7][16];                                  /* banks 1-7 */
    int    n;
    uint8  mode, addr;
    int    fixed;                                       /* RTCTIME given : the time does not come from the host */
    struct tm fixed_tm;
    double offset;                                      /* seconds added to the local time of the host */
    int    week_off;                                    /* days added to the day of the week of the host */
} rtc;

static int bcd (int v)
{
    return ((v / 10) << 4) | (v % 10);
}

static int unbcd (uint8 v)
{
    return (v >> 4) * 10 + (v & 15);
}

static void rtc_set_tm (const struct tm *t)
{
    uint8 *r = rtc.reg[0];

    r[0] = (uint8) bcd (t->tm_sec);
    r[1] = (uint8) bcd (t->tm_min);
    r[2] = (uint8) bcd (t->tm_hour);
    r[3] = (uint8) (1u << t->tm_wday);
    r[4] = (uint8) bcd (t->tm_mday);
    r[5] = (uint8) bcd (t->tm_mon + 1);
    r[6] = (uint8) bcd (t->tm_year % 100);
}

/* Local time of the host, as a count of seconds of a naive calendar (timegm of the broken-down local time), with its fraction */
static double host_local (void)
{
    struct timeval tv;
    time_t now;
    struct tm t;

    gettimeofday (&tv, NULL);
    now = tv.tv_sec;
    localtime_r (&now, &t);
    return (double) timegm (&t) + (double) tv.tv_usec / 1.0e6;
}

static time_t regs_time (void)
{
    uint8 *r = rtc.reg[0];
    struct tm t;

    memset (&t, 0, sizeof (t));
    t.tm_sec = unbcd (r[0]);
    t.tm_min = unbcd (r[1]);
    t.tm_hour = unbcd (r[2]);
    t.tm_mday = unbcd (r[4]);
    t.tm_mon = unbcd (r[5]) - 1;
    t.tm_year = 100 + unbcd (r[6]);
    return timegm (&t);
}

/* Host mode : the offset between the registers and the host, after a write of the time or the fall of STOP */
static void rtc_host_offset (void)
{
    double h = host_local ();
    time_t v = regs_time ();
    struct tm t;
    int w, k;

    rtc.offset = (double) v - h;                        /* the time written lasts a full second from now */
    gmtime_r (&v, &t);
    for (w = 0, k = 0; k < 7; k++)
        if (rtc.reg[0][3] & (1u << k))
            w = k;
    rtc.week_off = ((w - t.tm_wday) % 7 + 7) % 7;
}

static void rtc_update (void)
{
    time_t v;
    struct tm t;

    if (rtc.reg[0][0xF] & 0x01)                         /* STOP */
        return;
    v = (time_t) floor (host_local () + rtc.offset);
    gmtime_r (&v, &t);
    t.tm_wday = (t.tm_wday + rtc.week_off) % 7;
    rtc_set_tm (&t);
}

static void rtc_power_up (int lost)
{
    struct tm t;
    time_t now = time (NULL);

    memset (rtc.reg, 0, sizeof (rtc.reg));
    if (lost) {
        memset (&t, 0, sizeof (t));
        t.tm_mday = 1;
        t.tm_year = 100;
        t.tm_wday = 6;                                  /* 2000-01-01 was a Saturday */
    } else if (rtc.fixed)
        t = rtc.fixed_tm;
    else
        localtime_r (&now, &t);
    rtc_set_tm (&t);
    if (lost)
        rtc.reg[0][0xE] = 0x02;                         /* VLF */
    rtc_host_offset ();                                 /* the registers from now on, in real time */
}

static void rtc_select (int on)
{
    rtc.n = 0;
}

static uint8 rtc_xfer (uint8 mosi)
{
    uint8 r = 0xFF;
    int k = rtc.n++, bank;

    if (k == 0) {
        rtc.mode = (uint8) (mosi >> 4);
        rtc.addr = (uint8) (mosi & 15);
        rtc_update ();                                  /* the counters are fixed at the start of the communication */
        return r;
    }
    bank = (rtc.mode & 7) - 1;
    if (bank < 0)
        return r;
    if (rtc.mode & 8)
        r = rtc.reg[bank][rtc.addr];
    else {
        int restart = bank == 0 && rtc.addr == 0xF && (rtc.reg[0][0xF] & 0x01) && !(mosi & 0x01);

        rtc.reg[bank][rtc.addr] = mosi;
        if (restart || (bank == 0 && rtc.addr <= 6))
            rtc_host_offset ();                         /* the host clock, shifted to the time written */
    }
    rtc.addr = (uint8) ((rtc.addr + 1) & 15);
    return r;
}

/* The engine ---------------------------------------------------------------------------------------------------- */

static int selected (int line)
{
    return line != NONE && !((spi.cs >> line) & 1);
}

static uint8 exchange (uint8 mosi)
{
    uint8 r = 0xFF;

    if (selected (line_echo))
        r &= echo_xfer (mosi);
    if (selected (line_mram))
        r &= mram_xfer (mosi);
    if (selected (line_rtc))
        r &= rtc_xfer (mosi);
    return r;
}

static void spi_irq (void)
{
    int lvl = (spi.dr && (spi.ctrl & 0x20)) || (spi.txe && (spi.ctrl & 0x10));

    m63f09_irq (M63_LINE_EIRQ + SPI_LINE, lvl);
}

static void spi_start (void)
{
    double ticks = (16.0 + ((spi.ctrl >> 2) & 1)) * ((double) spi.div + 1.0) + 2.0;
    double c = ticks * (double) m63f09_cpu_hz / PERCLK_HZ;

    spi.tx_pending = 0;
    spi.txe = 1;                                        /* the transmit register is taken */
    spi.busy = 1;
    spi.cur_rx = exchange (spi.tx);
    sim_activate (&spi_unit, c < 1.0 ? 1 : (int32) (c + 0.5));
}

static t_stat spi_svc (UNIT *uptr)
{
    spi.busy = 0;
    spi.rx = spi.cur_rx;
    spi.bytes++;
    if (spi.dr)
        spi.dr_ovr = 1;
    else
        spi.dr = 1;
    if (spi.tx_pending && !(spi.ctrl & 0x02))
        spi_start ();
    spi_irq ();
    return SCPE_OK;
}

static int spi_rd (void *ctx, uint32 off, uint8 *val)
{
    off &= 3;
    if (spi.ctrl & 0x01) {
        if (off == 0)
            *val = (uint8) (spi.div >> 8);
        else if (off == 1) {
            *val = (uint8) spi.div;
            spi.ctrl &= (uint8) ~0x01;
        } else
            *val = 0;
        return 0;
    }
    switch (off) {
    case 0:
        *val = spi.rx;
        spi.dr = 0;
        if (spi.dr_ovr) {                               /* a byte arrived meanwhile : DR again */
            spi.dr_ovr = 0;
            spi.dr = 1;
        }
        spi_irq ();
        break;
    case 1:
        *val = (uint8) ((spi.dr << 7) | (spi.txe << 6) | spi.ctrl);
        break;
    case 2:
        *val = (uint8) (spi.cs >> 8);
        break;
    default:
        *val = (uint8) spi.cs;
        break;
    }
    return 0;
}

static void set_cs (uint16 v)
{
    uint16 old = spi.cs;

    spi.cs = v;
    if (line_mram != NONE && (((old ^ v) >> line_mram) & 1))
        mram_select (!((v >> line_mram) & 1));
    if (line_rtc != NONE && (((old ^ v) >> line_rtc) & 1))
        rtc_select (!((v >> line_rtc) & 1));
}

static int spi_wr (void *ctx, uint32 off, uint8 val)
{
    off &= 3;
    if (spi.ctrl & 0x01) {
        if (off == 0)
            spi.div = (uint16) ((spi.div & 0x00FF) | (val << 8));
        else if (off == 1) {
            spi.div = (uint16) ((spi.div & 0xFF00) | val);
            spi.ctrl &= (uint8) ~0x01;
        }
        return 0;
    }
    switch (off) {
    case 0:
        spi.tx = val;
        if (spi.txe) {
            spi.txe = 0;
            spi.tx_pending = 1;
        }
        if (!spi.busy && !(spi.ctrl & 0x02))
            spi_start ();
        break;
    case 1:
        spi.ctrl = (uint8) (val & 0x3F);
        break;
    case 2:
        set_cs ((uint16) ((spi.cs & 0x00FF) | (val << 8)));
        break;
    default:
        set_cs ((uint16) ((spi.cs & 0xFF00) | val));
        break;
    }
    spi_irq ();
    return 0;
}

static t_stat spi_reset (DEVICE *dptr)
{
    static int first = 1;

    sim_cancel (&spi_unit);
    if (!first)
        set_cs (0xFFFF);                                /* deselects the slaves */
    memset (&spi, 0, sizeof (spi));
    spi.cs = 0xFFFF;
    spi.txe = 1;
    if (first) {
        rtc_power_up (0);
        first = 0;
    }
    spi_irq ();
    m63f09_io_register (SPI_BASE, 4, spi_rd, spi_wr, NULL, &spi_dev);
    return SCPE_OK;
}

/* SCP ----------------------------------------------------------------------------------------------------------- */

static t_stat set_line (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    int *p = val == 0 ? &line_mram : (val == 1 ? &line_rtc : &line_echo);
    t_stat r;
    t_value v;

    if (!cptr)
        return SCPE_ARG;
    if (!strcmp (cptr, "NONE")) {
        *p = NONE;
        return SCPE_OK;
    }
    v = get_uint (cptr, 10, 15, &r);
    if (r != SCPE_OK)
        return r;
    *p = (int) v;
    return SCPE_OK;
}

static t_stat set_opt (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value v;
    FILE *f;

    switch (val) {
    case 0:                                             /* MRAMWP */
        if (!cptr)
            return SCPE_ARG;
        v = get_uint (cptr, 10, 1, &r);
        if (r != SCPE_OK)
            return r;
        mram.wp = (int) v;
        return SCPE_OK;
    case 1:                                             /* MRAMFILE */
        if (!cptr || !*cptr)
            return SCPE_ARG;
        strlcpy (mram.path, cptr, sizeof (mram.path));
        memset (mram.mem, 0, MRAM_SIZE);
        f = fopen (mram.path, "rb");
        if (f) {
            if (fread (mram.mem, 1, MRAM_SIZE, f) == 0 && ferror (f)) {
                fclose (f);
                return SCPE_IOERR;
            }
            fclose (f);
        }
        return SCPE_OK;
    case 2:                                             /* RTCTIME=YYMMDDhhmmss */
        if (!cptr || strlen (cptr) != 12)
            return SCPE_ARG;
        {
            int d[6], i;
            struct tm t;
            time_t tt;

            for (i = 0; i < 6; i++) {
                if (cptr[2 * i] < '0' || cptr[2 * i] > '9' || cptr[2 * i + 1] < '0' || cptr[2 * i + 1] > '9')
                    return SCPE_ARG;
                d[i] = (cptr[2 * i] - '0') * 10 + cptr[2 * i + 1] - '0';
            }
            memset (&t, 0, sizeof (t));
            t.tm_year = 100 + d[0];
            t.tm_mon = d[1] - 1;
            t.tm_mday = d[2];
            t.tm_hour = d[3];
            t.tm_min = d[4];
            t.tm_sec = d[5];
            tt = timegm (&t);
            gmtime_r (&tt, &t);                         /* normalised, with the day of the week */
            rtc.fixed = 1;
            rtc.fixed_tm = t;
            rtc_power_up (0);
        }
        return SCPE_OK;
    case 3:                                             /* RTCLOST */
        rtc_power_up (1);
        return SCPE_OK;
    default:                                            /* RTCHOST */
        rtc.fixed = 0;
        rtc_power_up (0);
        return SCPE_OK;
    }
}

static t_stat show_spi (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    char m[8], r[8], e[8];

    sprintf (m, line_mram == NONE ? "none" : "SS%d", line_mram);
    sprintf (r, line_rtc == NONE ? "none" : "SS%d", line_rtc);
    sprintf (e, line_echo == NONE ? "none" : "SS%d", line_echo);
    rtc_update ();
    fprintf (st, "MRAM %s (status %02X, WP %d%s%s%s), RTC %s (20%02X-%02X-%02X %02X:%02X:%02X, flags %02X), test slave %s, %u bytes",
             m, mram.status, mram.wp, mram.sleep ? ", asleep" : "", mram.path[0] ? ", file " : "", mram.path, r,
             rtc.reg[0][6], rtc.reg[0][5], rtc.reg[0][4], rtc.reg[0][2], rtc.reg[0][1], rtc.reg[0][0], rtc.reg[0][0xE], e,
             spi.bytes);
    fputc ('\n', st);
    return SCPE_OK;
}

UNIT spi_unit = { UDATA (&spi_svc, 0, 0) };

REG spi_reg[] = {
    { HRDATAD (CTRL, spi.ctrl, 6, "control (bits 5-0)") },
    { HRDATAD (DIV, spi.div, 16, "divisor D : a half period of SCLK is D + 1 periods of PERCLK") },
    { HRDATAD (CS, spi.cs, 16, "select lines SS15-SS0 (active low)") },
    { HRDATAD (TX, spi.tx, 8, "byte to send") },
    { HRDATAD (RX, spi.rx, 8, "received byte") },
    { FLDATAD (DR, spi.dr, 0, "a byte has been received") },
    { FLDATAD (TXE, spi.txe, 0, "the transmit register is free") },
    { DRDATAD (BYTES, spi.bytes, 32, "bytes transferred"), REG_RO },
    { HRDATAD (MRAMSR, mram.status, 8, "status register of the MRAM") },
    { BRDATAD (RTCB1, rtc.reg[0], 16, 8, 16, "bank 1 of the RTC") },
    { BRDATAD (RTCB4, rtc.reg[3], 16, 8, 16, "bank 4 of the RTC (RAM)") },
    { BRDATAD (RTCB5, rtc.reg[4], 16, 8, 16, "bank 5 of the RTC (RAM)") },
    { BRDATAD (RTCB6, rtc.reg[5], 16, 8, 16, "bank 6 of the RTC (RAM)") },
    { BRDATAD (RTCB7, rtc.reg[6], 16, 8, 16, "bank 7 of the RTC (RAM)") },
    { NULL }
};

MTAB spi_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "SLAVES", "MRAM", &set_line, &show_spi, NULL,
      "MRAM=n|NONE : select line of the MRAM MR25H256A (1 by default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, NULL, "RTC", &set_line, NULL, NULL, "RTC=n|NONE : select line of the RTC RX4111CE (2)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 2, NULL, "ECHO", &set_line, NULL, NULL,
      "ECHO=n|NONE : the test slave of soc63f09 (answers the previous byte, $A5 first ; none by default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, NULL, "MRAMWP", &set_opt, NULL, NULL, "MRAMWP=0|1 : level of the WP pin of the MRAM" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_NC, 1, NULL, "MRAMFILE", &set_opt, NULL, NULL,
      "MRAMFILE=path : the content of the MRAM, read now and written back after each WRITE" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 2, NULL, "RTCTIME", &set_opt, NULL, NULL,
      "RTCTIME=YYMMDDhhmmss : the RTC starts at that time (then real time)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 3, NULL, "RTCLOST", &set_opt, NULL, NULL, "RTCLOST : the battery was lost (VLF = 1)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 4, NULL, "RTCHOST", &set_opt, NULL, NULL,
      "RTCHOST : the RTC gives the local date and time of the host (default)" },
    { 0 }
};

DEVICE spi_dev = {
    "SPI", &spi_unit, spi_reg, spi_mod,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, &spi_reset, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
