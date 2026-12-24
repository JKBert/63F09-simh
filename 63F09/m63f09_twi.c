/* m63f09_twi.c: TWI (I2C master) 63F54 of the 63F09 SoC and an I2C EEPROM on its bus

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

   Source: 63F54.vhd and the chapter "Le TWI 63F54" of the manual.  TWI0 at $FFFEB000, eight bytes, interrupt EIRQ12.
     +0  read: received byte (clears DR) ; write: byte to send (clears TXE ; a byte written while the previous one still waits
         replaces it)
     +1  write: command, 4 RST, 3 STOP, 2 MACK, 1 R/W, 0 START ; read: the command not yet taken, or 0
     +2  control : 7 DR, 6 TXE, 5 RXIE, 4 TXIE, 3 ACK, 2 AERR, 1 BUSY, 0 TEN (bits 5, 4 and 0 are written)
     +3  state (read) : 01 ready, 02 START, 03 STOP, 04 read, 05 write, 06 address, 07 hold, 08 / 09 byte read with / without
         the acknowledge of the master, 10 / 11 waiting for the acknowledge of the slave (address / byte)
     +4, +5  divisor D (MSB, LSB) ; +6 address bits 9-8 (reads $F0 + them), +7 address bits 7-0
   The model works command by command, at the level of the bytes of the bus : START (when the bus is idle : START, the
   address (two bytes and, for a read, a repeated START and the header again with 10 bits) then one byte), the next byte of an open
   transaction (same address and direction), a repeated START (address or direction changed), STOP alone after a transaction
   without STOP.  An address or a byte not acknowledged by the slave : AERR, the byte is not sent, the controller sends the STOP
   itself.  A read with MACK holds SCL low until the received byte has been read.  A command written while the controller works
   waits for it.  Times : a phase of SCL lasts D + 1 periods of PERCLK (400 MHz, fixed), a bit 4 phases, a byte 9 bits, a START,
   a repeated START or a STOP 4 phases.  Interrupt : (DR and RXIE) or (TXE and TXIE) ; a byte received while DR is set is kept and
   raises DR again once it has been cleared.
   I2C EEPROM on the bus (the model of soc63f09 --twi-eeprom) : SET TWI EEPROM=hh (its 7-bit address, hexadecimal) | NONE (default
   none), EEPROMPAGE=n (bytes of a page of write, a power of 2 ; 0 : the whole memory), EEPROMWR=us (write cycle : the address is
   not acknowledged meanwhile), EEPROMFILE=path (256 bytes, read now, written back after each write).  256 bytes, erased ($FF) at
   the start ; byte and sequential write, random read (word address, repeated START, read), current-address read, sequential
   read ; the address pointer goes on only after a byte acknowledged by the master (as the model of soc63f09).
   Not modelled: the clock stretching of a slave, the arbitration, the exact state codes during a byte (the state of the byte).
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"

#define TWI_BASE    0xFFFFEB000ULL
#define TWI_LINE    12
#define PERCLK_HZ   400000000.0

/* engine states (codes of the state register) */
#define S_READY     0x01
#define S_START     0x02
#define S_STOP      0x03
#define S_READ      0x04
#define S_WRITE     0x05
#define S_ADDRESS   0x06
#define S_HOLD      0x07
#define S_MACK      0x08
#define S_NOMACK    0x09

static struct {
    uint8  tx, rx;
    uint8  ctrl;                                        /* RXIE (5), TXIE (4), TEN (0) */
    uint16 div;
    uint16 addr;                                        /* 10 bits */
    uint8  cmd;                                         /* command waiting, valid while cmd_valid */
    int    cmd_valid;
    int    txe, dr, dr_ovr, tx_pending;
    int    ack, aerr, busy;
    int    state;
    uint16 open_addr;                                   /* address and direction of the open transaction */
    int    open_rw;
    uint8  mode;                                        /* the command being executed */
    int    after;                                       /* what the event does : see twi_svc */
    uint32 bytes;
} twi;

enum { A_NONE, A_DONE, A_RXDONE, A_ACKBIT };

extern DEVICE twi_dev;
UNIT twi_unit;

/* The EEPROM ---------------------------------------------------------------------------------------------------- */

enum { E_IDLE, E_ADDRESS, E_WORD, E_WDATA, E_RDATA };

static struct {
    int    addr7;                                       /* -1 : none */
    uint8  mem[256];
    int    phase;
    unsigned ptr;
    unsigned page;
    uint32 wr_us;
    double busy_until;
    int    written;
    char   path[CBUFSIZE];
    uint32 starts, stops, reads, writes;
} eep = { -1 };

static void eep_save (void)
{
    FILE *f;

    if (!eep.path[0] || !(f = fopen (eep.path, "wb")))
        return;
    fwrite (eep.mem, 1, sizeof (eep.mem), f);
    fclose (f);
}

/* The EDID of the screen, at $3F as the HDMI transmitter gives it (SET GFX MONITOR) */
#define EDID_ADDR   0x3F

static struct {
    int    phase;
    unsigned ptr;
} scr;

static int scr_write (uint8 b)
{
    switch (scr.phase) {
    case E_ADDRESS:
        if ((b >> 1) == EDID_ADDR && m63f09_gfx_edid (0) >= 0) {
            scr.phase = (b & 1) ? E_RDATA : E_WORD;
            return 1;
        }
        scr.phase = E_IDLE;
        return 0;
    case E_WORD:
        scr.ptr = b;
        return 1;
    default:
        return 0;
    }
}

static void bus_start (void)
{
    scr.phase = E_ADDRESS;
    if (eep.addr7 < 0)
        return;
    eep.phase = E_ADDRESS;
    eep.starts++;
}

static void bus_stop (void)
{
    scr.phase = E_IDLE;
    if (eep.addr7 < 0)
        return;
    eep.phase = E_IDLE;
    eep.stops++;
    if (eep.written) {
        eep.written = 0;
        eep.busy_until = sim_gtime () + (double) eep.wr_us * (double) m63f09_cpu_hz / 1.0e6;
        eep_save ();
    }
}

/* A byte written by the master : 1 when it is acknowledged */
static int eep_write (uint8 b);

static int bus_write (uint8 b)
{
    int a = eep_write (b), s = scr_write (b);

    return a || s;
}

static int eep_write (uint8 b)
{
    switch (eep.addr7 < 0 ? E_IDLE : eep.phase) {
    case E_ADDRESS:
        if ((b >> 1) == eep.addr7 && sim_gtime () >= eep.busy_until) {
            eep.phase = (b & 1) ? E_RDATA : E_WORD;
            return 1;
        }
        eep.phase = E_IDLE;
        return 0;
    case E_WORD:
        eep.ptr = b;
        eep.phase = E_WDATA;
        return 1;
    case E_WDATA:
        eep.mem[eep.ptr] = b;
        if (eep.page)
            eep.ptr = (eep.ptr & ~(eep.page - 1)) | ((eep.ptr + 1) & (eep.page - 1));
        else
            eep.ptr = (eep.ptr + 1) & 0xFF;
        eep.writes++;
        eep.written = 1;
        return 1;
    default:
        return 0;
    }
}

/* A byte read by the master (no slave : the lines stay high, $FF) ; mack : the master acknowledges it */
static uint8 bus_read (int mack)
{
    uint8 v;

    if (scr.phase == E_RDATA) {
        int e = m63f09_gfx_edid (scr.ptr);

        if (mack)
            scr.ptr++;
        else
            scr.phase = E_IDLE;
        return e < 0 ? 0xFF : (uint8) e;
    }
    if (eep.addr7 < 0 || eep.phase != E_RDATA)
        return 0xFF;
    v = eep.mem[eep.ptr];
    eep.reads++;
    if (mack)
        eep.ptr = (eep.ptr + 1) & 0xFF;
    else
        eep.phase = E_IDLE;
    return v;
}

/* The engine ---------------------------------------------------------------------------------------------------- */

static void twi_irq (void)
{
    int lvl = (twi.dr && (twi.ctrl & 0x20)) || (twi.txe && (twi.ctrl & 0x10));

    m63f09_irq (M63_LINE_EIRQ + TWI_LINE, lvl);
}

static int32 phases (int n)
{
    double c = (double) n * ((double) twi.div + 1.0) * (double) m63f09_cpu_hz / PERCLK_HZ;

    return c < 1.0 ? 1 : (int32) (c + 0.5);
}

static void take_tx (void)
{
    if (twi.tx_pending) {
        twi.tx_pending = 0;
        twi.txe = 1;
    }
}

/* Sends the address of a new transaction (START or repeated START already counted) : phases used, 0 if refused */
static int send_address (int rw, int *ph)
{
    if (twi.ctrl & 0x01) {                              /* 10 bits : header (write), low byte, and for a read Sr + header */
        uint8 hdr = (uint8) (0xF0 | ((twi.addr >> 7) & 0x06));

        *ph += 36;
        if (!bus_write (hdr))
            return 0;
        *ph += 36;
        if (!bus_write ((uint8) twi.addr))
            return 0;
        if (rw) {
            bus_start ();
            *ph += 4 + 36;
            if (!bus_write ((uint8) (hdr | 1)))
                return 0;
        }
        return 1;
    }
    *ph += 36;
    return bus_write ((uint8) (((twi.addr & 0x7F) << 1) | rw));
}

/* One byte of the command (the transaction is open) : schedules its end */
static void data_byte (int ph)
{
    if (twi.mode & 0x02) {                              /* read */
        twi.rx = bus_read ((twi.mode & 0x04) != 0);
        twi.state = S_READ;
        twi.after = A_RXDONE;
        sim_activate (&twi_unit, phases (ph + 32));     /* the 8 bits ; the acknowledge bit comes after */
        return;
    }
    ph += 36;
    twi.state = S_WRITE;
    if (!bus_write (twi.tx)) {
        twi.aerr = 1;
        twi.ack = 0;
        bus_stop ();
        twi.state = S_STOP;
        twi.after = A_DONE;
        sim_activate (&twi_unit, phases (ph + 4));
        return;
    }
    twi.ack = 1;
    if (twi.mode & 0x08) {
        bus_stop ();
        ph += 4;
        twi.state = S_STOP;
    }
    twi.after = A_DONE;
    sim_activate (&twi_unit, phases (ph));
}

static void run_command (void)
{
    uint8 c = twi.cmd;
    int rw = (c >> 1) & 1, ph = 0;

    twi.cmd_valid = 0;
    if (c & 0x01) {                                     /* START */
        twi.busy = 1;
        twi.mode = c;
        take_tx ();
        if (twi.state == S_HOLD && twi.open_addr == twi.addr && twi.open_rw == rw) {
            data_byte (0);                              /* next byte of the open transaction */
            return;
        }
        twi.aerr = 0;
        twi.ack = 0;
        bus_start ();                                   /* START, or repeated START */
        ph = 4;
        twi.open_addr = twi.addr;
        twi.open_rw = rw;
        twi.state = S_ADDRESS;
        if (!send_address (rw, &ph)) {
            twi.aerr = 1;
            bus_stop ();
            twi.state = S_STOP;
            twi.after = A_DONE;
            sim_activate (&twi_unit, phases (ph + 4));
            return;
        }
        twi.ack = 1;
        data_byte (ph);
        return;
    }
    if ((c & 0x08) && twi.state == S_HOLD) {            /* STOP alone */
        twi.busy = 1;
        bus_stop ();
        twi.state = S_STOP;
        twi.mode = c;
        twi.after = A_DONE;
        sim_activate (&twi_unit, phases (4));
    }
}

static t_stat twi_svc (UNIT *uptr)
{
    switch (twi.after) {
    case A_RXDONE:                                      /* the 8 bits of a read are in */
        twi.bytes++;
        if (twi.dr)
            twi.dr_ovr = 1;
        else
            twi.dr = 1;
        if (twi.mode & 0x04) {                          /* MACK : SCL held low until the byte is read */
            twi.state = S_MACK;
            twi.after = A_NONE;
            break;
        }
        twi.state = S_NOMACK;
        twi.after = A_ACKBIT;
        sim_activate (&twi_unit, phases (4));
        break;
    case A_ACKBIT:                                      /* the acknowledge bit of a read is over */
        twi.ack = 1;
        if (twi.mode & 0x08) {
            bus_stop ();
            twi.state = S_STOP;
            twi.after = A_DONE;
            sim_activate (&twi_unit, phases (4));
            break;
        }
        twi.state = S_HOLD;
        twi.busy = 0;
        twi.after = A_NONE;
        break;
    case A_DONE:
        twi.bytes++;
        twi.busy = 0;
        twi.state = twi.state == S_STOP ? S_READY : S_HOLD;
        twi.after = A_NONE;
        break;
    default:
        break;
    }
    if (twi.cmd_valid && !twi.busy && (twi.state == S_READY || twi.state == S_HOLD))
        run_command ();
    twi_irq ();
    return SCPE_OK;
}

static void twi_soft_reset (void)
{
    sim_cancel (&twi_unit);
    twi.state = S_READY;
    twi.busy = 0;
    twi.ack = twi.aerr = 0;
    twi.after = A_NONE;
    twi.cmd_valid = 0;
}

static int twi_rd (void *ctx, uint32 off, uint8 *val)
{
    switch (off & 7) {
    case 0:
        *val = twi.rx;
        twi.dr = 0;
        if (twi.dr_ovr) {
            twi.dr_ovr = 0;
            twi.dr = 1;
        }
        if (twi.state == S_MACK && !sim_is_active (&twi_unit)) {
            twi.after = A_ACKBIT;                       /* the byte is read : the master acknowledges it */
            sim_activate (&twi_unit, phases (4));
        }
        twi_irq ();
        break;
    case 1:
        *val = twi.cmd_valid ? twi.cmd : 0;
        break;
    case 2:
        *val = (uint8) ((twi.dr << 7) | (twi.txe << 6) | (twi.ctrl & 0x31) | (twi.ack << 3) | (twi.aerr << 2) |
                        ((twi.busy || twi.cmd_valid) << 1));
        break;
    case 3:
        *val = (uint8) twi.state;
        break;
    case 4:
        *val = (uint8) (twi.div >> 8);
        break;
    case 5:
        *val = (uint8) twi.div;
        break;
    case 6:
        *val = (uint8) (0xF0 | ((twi.addr >> 8) & 3));
        break;
    default:
        *val = (uint8) twi.addr;
        break;
    }
    return 0;
}

static int twi_wr (void *ctx, uint32 off, uint8 val)
{
    switch (off & 7) {
    case 0:
        twi.tx = val;
        if (twi.txe) {
            twi.txe = 0;
            twi.tx_pending = 1;
        }
        break;
    case 1:
        if (val & 0x10) {
            twi_soft_reset ();
            break;
        }
        twi.cmd = (uint8) (val & 0x0F);
        twi.cmd_valid = 1;
        if (!twi.busy && (twi.state == S_READY || twi.state == S_HOLD))
            run_command ();
        break;
    case 2:
        twi.ctrl = (uint8) (val & 0x31);
        break;
    case 4:
        twi.div = (uint16) ((twi.div & 0x00FF) | (val << 8));
        break;
    case 5:
        twi.div = (uint16) ((twi.div & 0xFF00) | val);
        break;
    case 6:
        twi.addr = (uint16) ((twi.addr & 0x0FF) | ((val & 3) << 8));
        break;
    default:
        twi.addr = (uint16) ((twi.addr & 0x300) | val);
        break;
    }
    twi_irq ();
    return 0;
}

static t_stat twi_reset (DEVICE *dptr)
{
    sim_cancel (&twi_unit);
    memset (&twi, 0, sizeof (twi));
    twi.txe = 1;
    twi.state = S_READY;
    if (eep.addr7 >= 0)
        eep.phase = E_IDLE;
    twi_irq ();
    m63f09_io_register (TWI_BASE, 8, twi_rd, twi_wr, NULL, &twi_dev);
    return SCPE_OK;
}

/* SCP ----------------------------------------------------------------------------------------------------------- */

static t_stat set_eep (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value v;
    FILE *f;

    if (!cptr || !*cptr)
        return SCPE_ARG;
    switch (val) {
    case 0:                                             /* EEPROM=hh | NONE */
        if (!strcmp (cptr, "NONE")) {
            eep.addr7 = -1;
            return SCPE_OK;
        }
        v = get_uint (cptr, 16, 0x7F, &r);
        if (r != SCPE_OK)
            return r;
        if (eep.addr7 < 0)
            memset (eep.mem, 0xFF, sizeof (eep.mem));
        eep.addr7 = (int) v;
        eep.phase = E_IDLE;
        return SCPE_OK;
    case 1:                                             /* EEPROMPAGE */
        v = get_uint (cptr, 10, 256, &r);
        if (r != SCPE_OK || (v & (v - 1)))
            return SCPE_ARG;
        eep.page = (unsigned) v;
        return SCPE_OK;
    case 2:                                             /* EEPROMWR */
        v = get_uint (cptr, 10, 1000000, &r);
        if (r != SCPE_OK)
            return r;
        eep.wr_us = (uint32) v;
        return SCPE_OK;
    default:                                            /* EEPROMFILE */
        strlcpy (eep.path, cptr, sizeof (eep.path));
        memset (eep.mem, 0xFF, sizeof (eep.mem));
        if ((f = fopen (eep.path, "rb")) != NULL) {
            size_t n = fread (eep.mem, 1, sizeof (eep.mem), f);

            (void) n;                                   /* a shorter file leaves the rest erased */
            fclose (f);
        }
        return SCPE_OK;
    }
}

static t_stat show_eep (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    if (eep.addr7 < 0)
        fprintf (st, "no EEPROM");
    else
        fprintf (st, "EEPROM at $%02X (page %u, write cycle %u us%s%s), %u STARTs, %u STOPs, %u bytes read, %u written",
                 eep.addr7, eep.page, eep.wr_us, eep.path[0] ? ", file " : "", eep.path, eep.starts, eep.stops, eep.reads,
                 eep.writes);
    fputc ('\n', st);
    return SCPE_OK;
}

UNIT twi_unit = { UDATA (&twi_svc, 0, 0) };

REG twi_reg[] = {
    { HRDATAD (CTRL, twi.ctrl, 8, "control : RXIE (5), TXIE (4), TEN (0)") },
    { HRDATAD (DIV, twi.div, 16, "divisor D : a phase of SCL is D + 1 periods of PERCLK") },
    { HRDATAD (ADDR, twi.addr, 10, "address of the device") },
    { HRDATAD (STATE, twi.state, 8, "state of the controller") },
    { HRDATAD (TX, twi.tx, 8, "byte to send") },
    { HRDATAD (RX, twi.rx, 8, "received byte") },
    { FLDATAD (DR, twi.dr, 0, "a byte has been received") },
    { FLDATAD (TXE, twi.txe, 0, "the transmit register has been taken") },
    { FLDATAD (AERR, twi.aerr, 0, "acknowledge error") },
    { BRDATAD (EEPROM, eep.mem, 16, 8, 256, "content of the EEPROM") },
    { NULL }
};

MTAB twi_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "EEPROM", "EEPROM=hh|NONE", &set_eep, &show_eep, NULL,
      "An I2C EEPROM (256 bytes) at the 7-bit address hh, or none (default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, NULL, "EEPROMPAGE", &set_eep, NULL, NULL, "EEPROMPAGE=n : bytes of a page of write (0 : none)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 2, NULL, "EEPROMWR", &set_eep, NULL, NULL, "EEPROMWR=us : write cycle after a STOP" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_NC, 3, NULL, "EEPROMFILE", &set_eep, NULL, NULL,
      "EEPROMFILE=path : the 256 bytes, read now and written back after each write" },
    { 0 }
};

DEVICE twi_dev = {
    "TWI", &twi_unit, twi_reg, twi_mod,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, &twi_reset, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
