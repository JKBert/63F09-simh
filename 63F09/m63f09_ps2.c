/* m63f09_ps2.c: PS/2 63F20 of the 63F09 SoC (keyboard and mouse channels) and the keyboard and the mouse on its lines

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

   Source: 63F20.vhd and the chapter "Le PS/2 63F20" of the manual.  $FFFE2000 : keyboard at +0..+3, mouse at +4..+7, one interrupt
   EIRQ10 (the OR of the two channels).  Each channel :
     +0  read : status 7 IRQ, 5 TXDONE, 4 TXERR, 3 RXERR, 2 RXOVER, 1 TXBUSY, 0 RXAVAIL ; write : control 3 CLR (clears RXOVER,
         RXERR, TXERR, TXDONE), 2 TXIE, 1 RXIE, 0 EN (0 : CLK held low, the device is inhibited ; 0 after the reset)
     +1  read : a byte of the receive FIFO (16 bytes ; 0 when empty) ; write : a byte for the device (ignored while TXBUSY)
     +2  read : bytes in the FIFO ; +3 read : levels of the lines, 1 DAT, 0 CLK
   Interrupt of a channel : (RXIE and RXAVAIL) or (TXIE and (TXDONE or TXERR)).  Times (SYSCLK domain, frozen by a deep sleep) : a
   frame of 11 bits at 12.5 kHz (880 us) for a byte of the device ; for a byte to the device, the request (CLK low 200 us) then
   the frame, TXERR after 21.8 ms without a device.
   The devices (SET PS2 KEYBOARD|NOKEYBOARD, MOUSE|NOMOUSE, both present by default) answer the usual commands :
     keyboard : FF reset (FA AA), FE resend, F6 defaults, F5 disable, F4 enable, F3 typematic + byte, F2 identify (FA AB 83), F0 scan
     code set + byte (0 : FA 02), EE echo (EE), ED LEDs + byte ; others FE.
     mouse : FF reset (FA AA 00), F6, F5 / F4 (data reporting off / on), F3 sample rate + byte, F2 identify (FA 00), E8 resolution +
     byte, E6 E7 scaling, EA stream, F0 remote, EB read data (FA + a packet), E9 status (FA + three bytes) ; others FE.
   A device sends only while EN = 1 (it keeps its bytes while inhibited).  Input from the SCP : SET PS2 KEYS=text (scan codes of
   set 2, US layout, a make and a break for each character, with the left shift when needed ; no comma in the text : it separates
   the modifiers of SET), KBBYTES=hh:hh:... (raw bytes from the keyboard), MOUSE=dx:dy:buttons (a packet, when the reporting is
   on) ; SET PS2 CONSOLE : the keys of the console of the simulator go to the PS/2 keyboard instead of ACIA0 (NOCONSOLE).
   During a sleep of mode 2 or 3 the first byte of a device wakes the SoC (bit 5 of WAKE_MASK) and is lost (no clock).
   Not modelled: the frames on the lines (parity and framing errors never happen), the glitch filter, the typematic repeat, the delays
   of the crossings between E and SYSCLK (in the RTL a status read just after CLR still shows the old flags).
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"
#include "sim_video.h"

#define PS2_BASE    0xFFFFE2000ULL
#define PS2_LINE    10
#define FIFO_N      16
#define DQ_N        64

typedef struct {
    uint8  ctrl;                                        /* EN (0), RXIE (1), TXIE (2) */
    uint8  fifo[FIFO_N];
    int    head, n;
    int    rxover, rxerr, txerr, txdone, txbusy;
    uint8  tx;
    int    sending;                                     /* a byte of the device is on the lines */
    /* the device */
    int    present;
    uint8  dq[DQ_N];                                    /* bytes the device wants to send */
    int    dqh, dqn;
    uint8  last;                                        /* last byte sent, for FE */
    int    arg;                                         /* the command waiting for its argument byte, or 0 */
    int    enabled;                                     /* keyboard scanning / mouse data reporting */
    uint8  leds, rate, res;
} ch_t;

static ch_t ps2[2];
int m63f09_ps2_console = 0;

extern DEVICE ps2_dev;
UNIT ps2_unit[2];

static int32 us (double t)
{
    double c = t * (double) m63f09_cpu_hz / 1.0e6;

    return c < 1.0 ? 1 : (int32) (c + 0.5);
}

static int irq_of (const ch_t *c)
{
    return ((c->ctrl & 0x02) && c->n) || ((c->ctrl & 0x04) && (c->txdone || c->txerr));
}

static void ps2_irq (void)
{
    m63f09_irq (M63_LINE_EIRQ + PS2_LINE, irq_of (&ps2[0]) || irq_of (&ps2[1]));
}

/* the device of channel k sends its next byte if it may */
static void kick (int k)
{
    ch_t *c = &ps2[k];

    if (c->sending || c->txbusy || !(c->ctrl & 0x01) || !c->present || !c->dqn || sim_is_active (&ps2_unit[k]))
        return;
    c->sending = 1;
    sim_activate (&ps2_unit[k], us (880.0));
}

static void dev_put (int k, uint8 b)
{
    ch_t *c = &ps2[k];

    if (c->dqn < DQ_N) {
        c->dq[(c->dqh + c->dqn) % DQ_N] = b;
        c->dqn++;
    }
    if (c->dqn == 1 && m63f09_sleep_event (0x20)) {     /* deep sleep : the clock edge wakes the SoC, the byte is lost */
        c->dqn = 0;
        return;
    }
    kick (k);
}

static void kb_command (ch_t *c, uint8 b)
{
    int k = 0;

    if (c->arg) {
        switch (c->arg) {
        case 0xED: c->leds = b; dev_put (k, 0xFA); break;
        case 0xF3: c->rate = b; dev_put (k, 0xFA); break;
        case 0xF0: dev_put (k, 0xFA); if (b == 0) dev_put (k, 0x02); break;
        }
        c->arg = 0;
        return;
    }
    switch (b) {
    case 0xFF: c->dqn = 0; c->enabled = 1; c->leds = 0; dev_put (k, 0xFA); dev_put (k, 0xAA); break;
    case 0xFE: dev_put (k, c->last); break;
    case 0xF6: c->enabled = 1; dev_put (k, 0xFA); break;
    case 0xF5: c->enabled = 0; dev_put (k, 0xFA); break;
    case 0xF4: c->enabled = 1; dev_put (k, 0xFA); break;
    case 0xF2: dev_put (k, 0xFA); dev_put (k, 0xAB); dev_put (k, 0x83); break;
    case 0xEE: dev_put (k, 0xEE); break;
    case 0xED: case 0xF3: case 0xF0: c->arg = b; dev_put (k, 0xFA); break;
    default: dev_put (k, 0xFE); break;
    }
}

static void ms_command (ch_t *c, uint8 b)
{
    int k = 1;

    if (c->arg) {
        if (c->arg == 0xF3)
            c->rate = b;
        else
            c->res = b;
        dev_put (k, 0xFA);
        c->arg = 0;
        return;
    }
    switch (b) {
    case 0xFF: c->dqn = 0; c->enabled = 0; dev_put (k, 0xFA); dev_put (k, 0xAA); dev_put (k, 0x00); break;
    case 0xFE: dev_put (k, c->last); break;
    case 0xF6: case 0xF5: c->enabled = 0; dev_put (k, 0xFA); break;
    case 0xF4: c->enabled = 1; dev_put (k, 0xFA); break;
    case 0xF2: dev_put (k, 0xFA); dev_put (k, 0x00); break;
    case 0xE6: case 0xE7: case 0xEA: case 0xF0: dev_put (k, 0xFA); break;
    case 0xEB: dev_put (k, 0xFA); dev_put (k, 0x08); dev_put (k, 0x00); dev_put (k, 0x00); break;
    case 0xE9: dev_put (k, 0xFA); dev_put (k, (uint8) (c->enabled ? 0x20 : 0x00)); dev_put (k, c->res); dev_put (k, c->rate); break;
    case 0xF3: case 0xE8: c->arg = b; dev_put (k, 0xFA); break;
    default: dev_put (k, 0xFE); break;
    }
}

/* end of a frame : a byte of the device (sending) or the byte sent to the device (txbusy) */
static t_stat ps2_svc (UNIT *uptr)
{
    int k = (int) (uptr - ps2_unit);
    ch_t *c = &ps2[k];

    if (c->txbusy) {
        c->txbusy = 0;
        if (!c->present)
            c->txerr = 1;
        else {
            c->txdone = 1;
            if (k == 0)
                kb_command (c, c->tx);
            else
                ms_command (c, c->tx);
        }
    } else if (c->sending) {
        uint8 b = c->dq[c->dqh];

        c->sending = 0;
        if (c->ctrl & 0x01) {                           /* still enabled : the byte is received */
            c->dqh = (c->dqh + 1) % DQ_N;
            c->dqn--;
            c->last = b;
            if (c->n == FIFO_N)
                c->rxover = 1;
            else {
                c->fifo[(c->head + c->n) % FIFO_N] = b;
                c->n++;
            }
        }
    }
    kick (k);
    ps2_irq ();
    return SCPE_OK;
}

static int ps2_rd (void *ctx, uint32 off, uint8 *val)
{
    ch_t *c = &ps2[(off >> 2) & 1];

    switch (off & 3) {
    case 0:
        *val = (uint8) ((irq_of (c) << 7) | (c->txdone << 5) | (c->txerr << 4) | (c->rxerr << 3) | (c->rxover << 2) |
                        (c->txbusy << 1) | (c->n != 0));
        break;
    case 1:
        if (!c->n)
            *val = 0;
        else {
            *val = c->fifo[c->head];
            c->head = (c->head + 1) % FIFO_N;
            c->n--;
            ps2_irq ();
        }
        break;
    case 2:
        *val = (uint8) c->n;
        break;
    default:                                            /* the lines : CLK held low while inhibited or during a request */
        *val = (uint8) (0x02 | (((c->ctrl & 0x01) && !c->txbusy) ? 1 : 0));
        break;
    }
    return 0;
}

static int ps2_wr (void *ctx, uint32 off, uint8 val)
{
    int k = (int) ((off >> 2) & 1);
    ch_t *c = &ps2[k];

    switch (off & 3) {
    case 0:
        c->ctrl = (uint8) (val & 0x07);
        if (val & 0x08)
            c->rxover = c->rxerr = c->txerr = c->txdone = 0;
        if (!(c->ctrl & 0x01) && c->sending) {          /* inhibited during a frame : the device keeps its byte */
            c->sending = 0;
            sim_cancel (&ps2_unit[k]);
        }
        kick (k);
        break;
    case 1:
        if (c->txbusy)
            break;
        if (c->sending) {                               /* the request takes the lines : the device keeps its byte */
            c->sending = 0;
            sim_cancel (&ps2_unit[k]);
        }
        c->tx = val;
        c->txbusy = 1;
        sim_activate (&ps2_unit[k], us (c->present ? 200.0 + 880.0 : 200.0 + 21800.0));
        break;
    default:
        break;
    }
    ps2_irq ();
    return 0;
}

static t_stat ps2_reset (DEVICE *dptr)
{
    int k;

    for (k = 0; k < 2; k++) {
        ch_t *c = &ps2[k];

        sim_cancel (&ps2_unit[k]);
        c->ctrl = 0;
        c->head = c->n = 0;
        c->rxover = c->rxerr = c->txerr = c->txdone = c->txbusy = 0;
        c->sending = 0;
    }
    ps2_irq ();
    m63f09_io_register (PS2_BASE, 8, ps2_rd, ps2_wr, NULL, &ps2_dev);
    return SCPE_OK;
}

/* Keys : scan codes of set 2, US layout ------------------------------------------------------------------------- */

static int scan_of (int ch, int *shift)
{
    static const char *plain = "abcdefghijklmnopqrstuvwxyz1234567890-=[]\\;',./` ";
    static const uint8 code[] = {
        0x1C, 0x32, 0x21, 0x23, 0x24, 0x2B, 0x34, 0x33, 0x43, 0x3B, 0x42, 0x4B, 0x3A, 0x31, 0x44, 0x4D, 0x15, 0x2D, 0x1B, 0x2C,
        0x3C, 0x2A, 0x1D, 0x22, 0x35, 0x1A, 0x16, 0x1E, 0x26, 0x25, 0x2E, 0x36, 0x3D, 0x3E, 0x46, 0x45, 0x4E, 0x55, 0x54, 0x5B,
        0x5D, 0x4C, 0x52, 0x41, 0x49, 0x4A, 0x0E, 0x29 };
    static const char *shifted = "ABCDEFGHIJKLMNOPQRSTUVWXYZ!@#$%^&*()_+{}|:\"<>?~";
    static const char *base_of_shifted = "abcdefghijklmnopqrstuvwxyz1234567890-=[]\\;',./`";
    const char *p;

    *shift = 0;
    if (ch == '\r' || ch == '\n')
        return 0x5A;
    if (ch == '\t')
        return 0x0D;
    if (ch == 8 || ch == 127)
        return 0x66;
    if (ch == 27)
        return 0x76;
    if (ch && (p = strchr (plain, ch)) != NULL)
        return code[p - plain];
    if (ch && (p = strchr (shifted, ch)) != NULL) {
        *shift = 1;
        return code[strchr (plain, base_of_shifted[p - shifted]) - plain];
    }
    return -1;
}

void m63f09_ps2_key (int ch)
{
    int shift, sc = scan_of (ch, &shift);

    if (sc < 0 || !ps2[0].present || !ps2[0].enabled)
        return;
    if (shift)
        dev_put (0, 0x12);
    dev_put (0, (uint8) sc);
    dev_put (0, 0xF0);
    dev_put (0, (uint8) sc);
    if (shift) {
        dev_put (0, 0xF0);
        dev_put (0, 0x12);
    }
}

/* The keyboard and the mouse of the host, in the window of a graphics device --------------------------------------- */

/* A key of the window (SIM_KEY_*) goes down (or repeats) or up : its scan code of set 2, with $E0 for an extended key */
t_bool m63f09_ps2_window_key (uint32 key, int up)
{
    static const uint16 code[] = {                      /* in the order of sim_video.h ; $1xx : extended */
        0x05, 0x06, 0x04, 0x0C, 0x03, 0x0B, 0x83, 0x0A, 0x01, 0x09, 0x78, 0x07,                     /* F1 .. F12 */
        0x45, 0x16, 0x1E, 0x26, 0x25, 0x2E, 0x36, 0x3D, 0x3E, 0x46,                                 /* 0 .. 9 */
        0x1C, 0x32, 0x21, 0x23, 0x24, 0x2B, 0x34, 0x33, 0x43, 0x3B, 0x42, 0x4B, 0x3A, 0x31, 0x44, 0x4D, 0x15, 0x2D, 0x1B,
        0x2C, 0x3C, 0x2A, 0x1D, 0x22, 0x35, 0x1A,                                                   /* A .. Z */
        0x0E, 0x4E, 0x55, 0x54, 0x5B, 0x4C, 0x52, 0x5D, 0x61, 0x41, 0x49, 0x4A,                     /* ` - = [ ] ; ' \ <> , . / */
        0x17C, 0x7E, 0,                                                     /* print, scroll lock, pause (apart) */
        0x76, 0x66, 0x0D, 0x5A, 0x29,                                       /* escape, backspace, tab, enter, space */
        0x170, 0x171, 0x16C, 0x169, 0x17D, 0x17A,                           /* insert, delete, home, end, page up, down */
        0x175, 0x172, 0x16B, 0x174,                                         /* up, down, left, right */
        0x58, 0x77,                                                         /* caps lock, num lock */
        0x11, 0x111, 0x14, 0x114, 0x12, 0x59, 0x11F, 0x127, 0x12F,          /* alt, control, shift, window, menu */
        0x79, 0x7B, 0x69, 0x72, 0x7A, 0x6B, 0x74, 0x6C, 0x75, 0x7D, 0x70, 0x71, 0x73, 0x15A, 0x7C, 0x14A };  /* keypad */
    uint16 sc;

    if (!ps2[0].present || !ps2[0].enabled)
        return FALSE;
    if (key >= sizeof (code) / sizeof (code[0]))
        return TRUE;
    if (key == SIM_KEY_PAUSE) {                         /* one sequence at the press, nothing at the release */
        static const uint8 seq[] = { 0xE1, 0x14, 0x77, 0xE1, 0xF0, 0x14, 0xF0, 0x77 };
        int i;

        for (i = 0; !up && i < 8; i++)
            dev_put (0, seq[i]);
        return TRUE;
    }
    sc = code[key];
    if (sc & 0x100)
        dev_put (0, 0xE0);
    if (up)
        dev_put (0, 0xF0);
    dev_put (0, (uint8) sc);
    return TRUE;
}

/* A movement of the mouse of the window (dx to the right, dy downwards, buttons : 0 left, 1 right, 2 middle) ; also called with
   0, 0 to send what remains.  The movements add up while the mouse has bytes to send, a button is sent at once. */
t_bool m63f09_ps2_window_mouse (int dx, int dy, int buttons)
{
    static int ax = 0, ay = 0, sent = 0;
    ch_t *c = &ps2[1];
    int x, y;

    if (!c->present || !c->enabled) {
        ax = ay = sent = 0;
        return FALSE;
    }
    ax += dx;
    ay -= dy;                                           /* PS/2 : upwards is positive */
    if ((c->dqn && buttons == sent) || c->dqn > DQ_N - 3 || (!ax && !ay && buttons == sent))
        return TRUE;
    x = ax > 255 ? 255 : ax < -256 ? -256 : ax;
    y = ay > 255 ? 255 : ay < -256 ? -256 : ay;
    ax -= x;
    ay -= y;
    sent = buttons;
    dev_put (1, (uint8) (0x08 | (buttons & 7) | (x < 0 ? 0x10 : 0) | (y < 0 ? 0x20 : 0)));
    dev_put (1, (uint8) x);
    dev_put (1, (uint8) y);
    return TRUE;
}

/* SCP ----------------------------------------------------------------------------------------------------------- */

static t_stat ps2_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    char buf[CBUFSIZE], *p, *q;
    long v[3];
    int i;

    switch (val) {
    case 0: case 1: ps2[0].present = !val; if (!val) ps2[0].enabled = 1; return SCPE_OK;      /* KEYBOARD, NOKEYBOARD */
    case 2: case 3: ps2[1].present = val == 2; return SCPE_OK;                                  /* MOUSE (switch), NOMOUSE */
    case 4: case 5: m63f09_ps2_console = val == 4; return SCPE_OK;                              /* CONSOLE, NOCONSOLE */
    case 6:                                                                                     /* KEYS=text */
        if (!cptr)
            return SCPE_ARG;
        for (p = (char *) cptr; *p; p++)
            m63f09_ps2_key ((unsigned char) *p);
        return SCPE_OK;
    case 7:                                                                                     /* KBBYTES=hh:hh */
        if (!cptr)
            return SCPE_ARG;
        strlcpy (buf, cptr, sizeof (buf));
        for (p = strtok (buf, ":"); p; p = strtok (NULL, ":"))
            dev_put (0, (uint8) strtoul (p, NULL, 16));
        return SCPE_OK;
    default:                                                                                    /* MOUSE=dx:dy:b */
        if (!cptr)
            return SCPE_ARG;
        strlcpy (buf, cptr, sizeof (buf));
        for (i = 0, p = buf; i < 3; i++) {
            v[i] = strtol (p, &q, 10);
            if (q == p)
                return SCPE_ARG;
            p = (*q == ':') ? q + 1 : q;
        }
        if (!ps2[1].present || !ps2[1].enabled)
            return SCPE_OK;
        if (v[0] > 255) v[0] = 255;
        if (v[0] < -256) v[0] = -256;
        if (v[1] > 255) v[1] = 255;
        if (v[1] < -256) v[1] = -256;
        dev_put (1, (uint8) (0x08 | (v[2] & 7) | (v[0] < 0 ? 0x10 : 0) | (v[1] < 0 ? 0x20 : 0)));
        dev_put (1, (uint8) v[0]);
        dev_put (1, (uint8) v[1]);
        return SCPE_OK;
    }
}

static t_stat ps2_mouse_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    if (cptr && *cptr)
        return ps2_set (uptr, 8, cptr, desc);           /* MOUSE=dx:dy:b */
    return ps2_set (uptr, 2, cptr, desc);               /* MOUSE : the mouse is present */
}

static t_stat ps2_show (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "keyboard %s%s (LEDs %02X), mouse %s%s, console to %s", ps2[0].present ? "present" : "absent",
             ps2[0].enabled ? "" : " disabled", ps2[0].leds, ps2[1].present ? "present" : "absent",
             ps2[1].enabled ? ", reporting" : "", m63f09_ps2_console ? "the PS/2 keyboard" : "ACIA0");
    fputc ('\n', st);
    return SCPE_OK;
}

UNIT ps2_unit[2] = { { UDATA (&ps2_svc, 0, 0) }, { UDATA (&ps2_svc, 0, 0) } };

REG ps2_reg[] = {
    { HRDATAD (KBCTRL, ps2[0].ctrl, 3, "control of the keyboard channel") },
    { HRDATAD (MSCTRL, ps2[1].ctrl, 3, "control of the mouse channel") },
    { DRDATAD (KBCOUNT, ps2[0].n, 5, "bytes in the FIFO of the keyboard channel"), REG_RO },
    { DRDATAD (MSCOUNT, ps2[1].n, 5, "bytes in the FIFO of the mouse channel"), REG_RO },
    { HRDATAD (KBLEDS, ps2[0].leds, 8, "LEDs of the keyboard (last ED)") },
    { NULL }
};

MTAB ps2_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "STATE", "KEYBOARD", &ps2_set, &ps2_show, NULL, "A keyboard on the first channel" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, NULL, "NOKEYBOARD", &ps2_set, NULL, NULL, "No keyboard" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 2, NULL, "MOUSE", &ps2_mouse_set, NULL, NULL,
      "MOUSE : a mouse on the second channel ; MOUSE=dx:dy:buttons : a movement" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 3, NULL, "NOMOUSE", &ps2_set, NULL, NULL, "No mouse" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 4, NULL, "CONSOLE", &ps2_set, NULL, NULL, "The console of the simulator types on the PS/2 keyboard" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 5, NULL, "NOCONSOLE", &ps2_set, NULL, NULL, "The console goes to ACIA0 (default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_NC, 6, NULL, "KEYS", &ps2_set, NULL, NULL, "KEYS=text : the keyboard types the text" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 7, NULL, "KBBYTES", &ps2_set, NULL, NULL, "KBBYTES=hh:hh:... : raw bytes from the keyboard" },
    { 0 }
};

static t_stat ps2_init (DEVICE *dptr)
{
    static int first = 1;

    if (first) {
        ps2[0].present = ps2[1].present = 1;
        ps2[0].enabled = 1;
        ps2[1].rate = 100;
        ps2[1].res = 2;
        first = 0;
    }
    return ps2_reset (dptr);
}

DEVICE ps2_dev = {
    "PS2", ps2_unit, ps2_reg, ps2_mod,
    2, 16, 8, 1, 16, 8,
    NULL, NULL, &ps2_init, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
