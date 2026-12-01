/* m63f09_i2s.c: I2S controller 63F35 of the 63F09 SoC, and where its samples go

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

   Source: 63F35.vhd and the chapter "L'I2S 63F35" of the manual.  $FFFE3000, eight bytes, interrupt EIRQ11 :
     +0 read STATUS : 7 IRQ, 6 ACTIVE, 5 RXEMPTY, 4 TXFULL, 3 RXOVER, 2 TXUNDER, 1 TXLOW, 0 RXHIGH ;
        write CONTROL : 7 RXIE, 6 TXIE, 5 CLRERR, 4 LJ, 3-2 WORD (1, 2, 3, 4 bytes a sample), 1 RXEN, 0 TXEN
     +1 read RXDATA (0 when empty) / write TXDATA (lost when full) ; +2-+3 TXLEVEL / TXTHR ; +4-+5 RXLEVEL / RXTHR ; +6-+7 DIV
   FIFOs of 4096 bytes, samples most significant byte first, left then right.  IRQ = (TXIE and TXLOW) or (RXIE and RXHIGH),
   TXLOW = TXLEVEL <= TXTHR, RXHIGH = RXLEVEL >= RXTHR and RXLEVEL /= 0.  Reset : DIV = 3, TXTHR = RXTHR = 2048.
   The transmitter takes the next sample from the FIFO as soon as one is there (TXLEVEL counts the bytes after it) ; the clocks
   start when TXEN has its first sample, or with RXEN alone, and stop at the end of a frame once both are cleared ; a slot
   without a sample sends zeros and sets TXUNDER ; a received sample that does not fit is dropped and sets RXOVER.
   Times : BCLK = F / (2 (DIV + 1)), a frame is 64 BCLK (two slots of 32 bits) ; F = SYSCLK (24 MHz) as the SoC is built
   (I2S_AUDIO_CLK = false), or with SET I2S AUDIOCLK the audio clock : 24.576 MHz, or 22.5792 MHz when FAM44 (DIV bit 14).
   DIV = 3 : 46875 Hz from SYSCLK, 48000 or 44100 Hz from the audio clock.
   The samples sent : SET I2S PLAY[="command"] gives them to a player through a pipe (default : pacat --raw --format={FORMAT}
   --rate={RATE} --channels=2, {FORMAT} the format of PulseAudio (u8, s16be, s24be, s32be), {RATE} the rate in Hz ; for ALSA :
   aplay -t raw -f {FORMAT} -r {RATE} -c 2 works for 16 and 32 bits ; the pipe is opened when the clocks start, closed when
   they stop or when the rate or the size changes ; a full pipe holds the simulator back, so a sound plays at its real speed) ;
   ATTACH I2S file.wav writes them into a WAV file (the rate and the size of its first samples).
   The samples received : SET I2S LOOP (SD_IN = SD_OUT : each slot receives what it sends), SET I2S INFILE=path (raw samples
   in the format of the controller, then zeros), otherwise zeros.
   Not modelled : the slave mode (DIV bit 15 : without a codec there is no BCLK, nothing moves), the bit level (only whole
   slots), the delays of the crossings of the clock domains, MCLK, the stop of SYSCLK in the deep sleeps.
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"

#define I2S_BASE    0xFFFFE3000ULL
#define I2S_LINE    11                                  /* EIRQ11 */
#define FSIZE       4096u

static struct {
    uint8 ctrl;
    uint16 txthr, rxthr, div;
    uint8 txf[FSIZE], rxf[FSIZE];
    uint32 txr, txw, rxr, rxw;                          /* FIFO pointers (count = w - r) */
    int next_v;                                         /* the next sample of the transmitter is ready */
    uint32 next;
    int active, right, under, over, have_prev;
    uint32 cur;                                         /* sample of the slot on the wire */
    uint32 sent_l;                                      /* left sample sent in the current frame (for the outputs) */
} i2s;

static int loop = 0, audioclk = 0;
static char infile[256] = "";
static FILE *in_f = NULL;
static char player[512] = "";                           /* empty : no player */
static FILE *play_f = NULL;
static unsigned play_rate = 0, play_nb = 0;
static unsigned wav_rate = 0, wav_nb = 0;
static uint32 wav_bytes = 0;

UNIT i2s_unit;
DEVICE i2s_dev;

static unsigned nb (void)
{
    return ((i2s.ctrl >> 2) & 3) + 1;
}

static double fclk (void)
{
    if (!audioclk)
        return 24.0e6;
    return (i2s.div & 0x4000) ? 22.5792e6 : 24.576e6;
}

static double slot_s (void)
{
    return 32.0 * 2.0 * (double) ((i2s.div & 0x3FFF) + 1) / fclk ();
}

static unsigned rate (void)
{
    return (unsigned) (1.0 / (2.0 * slot_s ()) + 0.5);
}

static int32 cycles (double s)
{
    double c = s * (double) m63f09_cpu_hz;

    return c < 1.0 ? 1 : (int32) (c + 0.5);
}

static uint32 txlev (void)
{
    return i2s.txw - i2s.txr;
}

static uint32 rxlev (void)
{
    return i2s.rxw - i2s.rxr;
}

static void i2s_irq (void)
{
    int txlow = txlev () <= (uint32) (i2s.txthr & 0x1FFF);
    int rxhigh = rxlev () != 0 && rxlev () >= (uint32) (i2s.rxthr & 0x1FFF);

    m63f09_irq (M63_LINE_EIRQ + I2S_LINE, ((i2s.ctrl & 0x40) && txlow) || ((i2s.ctrl & 0x80) && rxhigh));
}

/* the transmitter takes its next sample as soon as it is in the FIFO */
static void fetch (void)
{
    unsigned k, n = nb ();
    uint32 v = 0;

    if (!(i2s.ctrl & 0x01) || i2s.next_v || txlev () < n)
        return;
    for (k = 0; k < n; k++)
        v |= (uint32) i2s.txf[i2s.txr++ % FSIZE] << (24 - 8 * k);
    i2s.next = v;
    i2s.next_v = 1;
}

/* the outputs ------------------------------------------------------------------------------------------------------- */

static void play_close (void)
{
    if (play_f) {
        pclose (play_f);
        play_f = NULL;
    }
}

static void play_open (void)
{
    char cmd[1024], fmt[16];
    const char *s;
    size_t o = 0;

    if (!player[0])
        return;
    play_rate = rate ();
    play_nb = nb ();
    sprintf (fmt, play_nb == 1 ? "u8" : "s%ube", 8 * play_nb);
    for (s = player; *s && o < sizeof (cmd) - 32; s++) {
        if (!strncmp (s, "{FORMAT}", 8)) {
            o += (size_t) sprintf (cmd + o, "%s", fmt);
            s += 7;
        }
        else if (!strncmp (s, "{RATE}", 6)) {
            o += (size_t) sprintf (cmd + o, "%u", play_rate);
            s += 5;
        }
        else
            cmd[o++] = *s;
    }
    cmd[o] = 0;
    play_f = popen (cmd, "w");
    if (play_f == NULL)
        sim_printf ("I2S: cannot start %s\n", cmd);
}

static void put_be (FILE *f, uint32 v, unsigned n, int u8)
{
    unsigned k;

    if (u8) {
        fputc ((int) (((v >> 24) ^ 0x80) & 0xFF), f);
        return;
    }
    for (k = 0; k < n; k++)
        fputc ((int) ((v >> (24 - 8 * k)) & 0xFF), f);
}

static void put_le (FILE *f, uint32 v, unsigned n)
{
    unsigned k;

    if (n == 1) {
        fputc ((int) (((v >> 24) ^ 0x80) & 0xFF), f);  /* WAV : 8-bit samples are unsigned */
        return;
    }
    for (k = 0; k < n; k++)
        fputc ((int) ((v >> (32 - 8 * n + 8 * k)) & 0xFF), f);
}

static void le32 (uint8 *p, uint32 v)
{
    p[0] = (uint8) v; p[1] = (uint8) (v >> 8); p[2] = (uint8) (v >> 16); p[3] = (uint8) (v >> 24);
}

static void wav_header (void)
{
    uint8 h[44];
    FILE *f = i2s_unit.fileref;

    memcpy (h, "RIFF", 4);
    le32 (h + 4, 36 + wav_bytes);
    memcpy (h + 8, "WAVEfmt ", 8);
    le32 (h + 16, 16);
    h[20] = 1; h[21] = 0;                               /* PCM */
    h[22] = 2; h[23] = 0;                               /* stereo */
    le32 (h + 24, wav_rate);
    le32 (h + 28, wav_rate * 2 * wav_nb);
    h[32] = (uint8) (2 * wav_nb); h[33] = 0;
    h[34] = (uint8) (8 * wav_nb); h[35] = 0;
    memcpy (h + 36, "data", 4);
    le32 (h + 40, wav_bytes);
    fseek (f, 0, SEEK_SET);
    fwrite (h, 1, 44, f);
    fseek (f, 0, SEEK_END);
}

/* a frame (left, right) went out */
static void output (uint32 l, uint32 r)
{
    unsigned n = nb ();

    if (player[0]) {
        if (play_f && (play_rate != rate () || play_nb != n))
            play_close ();
        if (!play_f)
            play_open ();
        if (play_f) {
            put_be (play_f, l, n, n == 1);
            put_be (play_f, r, n, n == 1);
        }
    }
    if (i2s_unit.flags & UNIT_ATT) {
        if (wav_nb == 0) {
            wav_rate = rate ();
            wav_nb = n;
            wav_bytes = 0;
            wav_header ();
        }
        put_le (i2s_unit.fileref, l, wav_nb);
        put_le (i2s_unit.fileref, r, wav_nb);
        wav_bytes += 2 * wav_nb;
    }
}

/* the sample received in a slot */
static uint32 input (uint32 sent)
{
    unsigned k, n = nb ();
    uint32 v = 0;
    int c;

    if (loop)
        return sent;
    if (in_f) {
        for (k = 0; k < n; k++) {
            c = fgetc (in_f);
            if (c == EOF) {
                fclose (in_f);
                in_f = NULL;
                return 0;
            }
            v |= (uint32) c << (24 - 8 * k);
        }
    }
    return v;
}

/* the clocks ------------------------------------------------------------------------------------------------------- */

static void start (void)
{
    int run = ((i2s.ctrl & 0x01) && i2s.next_v) || ((i2s.ctrl & 0x02) && !(i2s.ctrl & 0x01));

    if (i2s.active || !run || (i2s.div & 0x8000))
        return;
    i2s.active = 1;
    i2s.right = 0;
    i2s.have_prev = 0;
    sim_activate (&i2s_unit, cycles (slot_s () / 64.0));   /* the first falling edge of BCLK : the left slot begins */
}

static void stop (void)
{
    i2s.active = 0;
    sim_cancel (&i2s_unit);
    if (play_f)
        fflush (play_f);
    play_close ();
}

/* A slot begins (i2s.right : which one).  The slot before has ended : the receiver takes its sample, and after a right slot
   the frame goes to the outputs, or the clocks stop when nothing is enabled any more.  The transmitter takes the sample of
   the new slot (zeros and TXUNDER when there is none), then already the next one from the FIFO. */
static t_stat i2s_svc (UNIT *uptr)
{
    uint32 n = nb (), k, v;

    if (!i2s.active)
        return SCPE_OK;
    if (i2s.have_prev) {
        if (i2s.ctrl & 0x02) {
            v = input (i2s.cur) & (0xFFFFFFFFu << (32 - 8 * n));
            if (rxlev () <= FSIZE - n) {
                for (k = 0; k < n; k++)
                    i2s.rxf[i2s.rxw++ % FSIZE] = (uint8) (v >> (24 - 8 * k));
            }
            else
                i2s.over = 1;
        }
        if (i2s.right)
            i2s.sent_l = i2s.cur;
        else {
            if (i2s.ctrl & 0x01)
                output (i2s.sent_l, i2s.cur);
            if (!(i2s.ctrl & 0x03)) {                   /* end of a frame, nothing enabled : the clocks stop */
                stop ();
                i2s_irq ();
                return SCPE_OK;
            }
        }
    }
    i2s.cur = 0;
    if (i2s.ctrl & 0x01) {
        if (i2s.next_v) {
            i2s.cur = i2s.next & (0xFFFFFFFFu << (32 - 8 * n));
            i2s.next_v = 0;
        }
        else
            i2s.under = 1;
    }
    fetch ();
    i2s_irq ();
    i2s.have_prev = 1;
    sim_activate (uptr, cycles (slot_s ()));
    i2s.right = !i2s.right;
    return SCPE_OK;
}

/* the bus ---------------------------------------------------------------------------------------------------------- */

static int i2s_rd (void *ctx, uint32 off, uint8 *val)
{
    uint32 tl = txlev (), rl = rxlev ();
    int txlow = tl <= (uint32) (i2s.txthr & 0x1FFF);
    int rxhigh = rl != 0 && rl >= (uint32) (i2s.rxthr & 0x1FFF);
    int irq = ((i2s.ctrl & 0x40) && txlow) || ((i2s.ctrl & 0x80) && rxhigh);

    switch (off & 7) {
    case 0:
        *val = (uint8) ((irq << 7) | (i2s.active << 6) | ((rl == 0) << 5) | ((tl == FSIZE) << 4) | (i2s.over << 3) |
                        (i2s.under << 2) | (txlow << 1) | rxhigh);
        break;
    case 1:
        if (rl) {
            *val = i2s.rxf[i2s.rxr++ % FSIZE];
            i2s_irq ();
        }
        else
            *val = 0;
        break;
    case 2:
        *val = (uint8) (tl >> 8);
        break;
    case 3:
        *val = (uint8) tl;
        break;
    case 4:
        *val = (uint8) (rl >> 8);
        break;
    case 5:
        *val = (uint8) rl;
        break;
    case 6:
        *val = (uint8) (i2s.div >> 8);
        break;
    default:
        *val = (uint8) i2s.div;
        break;
    }
    return 0;
}

static int i2s_wr (void *ctx, uint32 off, uint8 val)
{
    switch (off & 7) {
    case 0:
        i2s.ctrl = val & 0xDF;
        if (val & 0x20)
            i2s.under = i2s.over = 0;
        if (!(i2s.ctrl & 0x01))
            i2s.next_v = 0;                             /* transmitter disabled : nothing is prefetched */
        fetch ();
        start ();
        break;
    case 1:
        if (txlev () < FSIZE)
            i2s.txf[i2s.txw++ % FSIZE] = val;
        fetch ();
        start ();
        break;
    case 2:
        i2s.txthr = (uint16) ((i2s.txthr & 0x00FF) | (val << 8));
        break;
    case 3:
        i2s.txthr = (uint16) ((i2s.txthr & 0xFF00) | val);
        break;
    case 4:
        i2s.rxthr = (uint16) ((i2s.rxthr & 0x00FF) | (val << 8));
        break;
    case 5:
        i2s.rxthr = (uint16) ((i2s.rxthr & 0xFF00) | val);
        break;
    case 6:
        i2s.div = (uint16) ((i2s.div & 0x00FF) | (val << 8));
        break;
    default:
        i2s.div = (uint16) ((i2s.div & 0xFF00) | val);
        break;
    }
    i2s_irq ();
    return 0;
}

static t_stat i2s_reset (DEVICE *dptr)
{
    stop ();
    memset (&i2s, 0, sizeof (i2s));
    i2s.div = 3;
    i2s.txthr = i2s.rxthr = 2048;
    i2s_irq ();
    m63f09_io_register (I2S_BASE, 8, i2s_rd, i2s_wr, NULL, &i2s_dev);
    return SCPE_OK;
}

/* SCP ----------------------------------------------------------------------------------------------------------- */

static t_stat i2s_attach (UNIT *uptr, CONST char *cptr)
{
    t_stat r = attach_unit (uptr, cptr);

    if (r != SCPE_OK)
        return r;
    wav_nb = 0;
    wav_bytes = 0;
    return SCPE_OK;
}

static t_stat i2s_detach (UNIT *uptr)
{
    if (!(uptr->flags & UNIT_ATT))
        return SCPE_OK;
    if (wav_nb)
        wav_header ();                                  /* the sizes */
    return detach_unit (uptr);
}

static t_stat i2s_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    switch (val) {
    case 0:                                             /* LOOP / NOLOOP */
    case 1:
        loop = !val;
        return SCPE_OK;
    case 2:                                             /* AUDIOCLK / SYSCLK */
    case 3:
        audioclk = val == 2;
        return SCPE_OK;
    case 4:                                             /* INFILE=path */
        if (!cptr || !*cptr)
            return SCPE_ARG;
        if (in_f)
            fclose (in_f);
        strlcpy (infile, cptr, sizeof (infile));
        in_f = fopen (infile, "rb");
        return in_f ? SCPE_OK : SCPE_OPENERR;
    case 5:                                             /* PLAY[="command"] */
        if (cptr && *cptr) {
            size_t l;

            if (*cptr == '"' || *cptr == '\'')
                cptr++;
            strlcpy (player, cptr, sizeof (player));
            l = strlen (player);
            if (l && (player[l - 1] == '"' || player[l - 1] == '\''))
                player[l - 1] = 0;
        }
        else
            strlcpy (player, "pacat --raw --format={FORMAT} --rate={RATE} --channels=2", sizeof (player));
        play_close ();
        return SCPE_OK;
    default:                                            /* NOPLAY */
        player[0] = 0;
        play_close ();
        return SCPE_OK;
    }
}

static t_stat i2s_show (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "BCLK from %s, %u Hz, %u-bit samples ; received : %s ; player : %s", audioclk ? "the audio clock" : "SYSCLK",
             rate (), 8 * nb (), loop ? "loopback" : in_f ? infile : "zeros", player[0] ? player : "none");
    fputc ('\n', st);
    return SCPE_OK;
}

UNIT i2s_unit = { UDATA (&i2s_svc, UNIT_ATTABLE | UNIT_SEQ, 0) };

REG i2s_reg[] = {
    { HRDATAD (CTRL, i2s.ctrl, 8, "control : RXIE (7), TXIE (6), LJ (4), WORD (3-2), RXEN (1), TXEN (0)") },
    { HRDATAD (DIV, i2s.div, 16, "SLAVE (15), FAM44 (14), divider (13-0)") },
    { HRDATAD (TXTHR, i2s.txthr, 16, "transmit threshold") },
    { HRDATAD (RXTHR, i2s.rxthr, 16, "receive threshold") },
    { HRDATAD (TXR, i2s.txr, 32, "transmit FIFO : read pointer") },
    { HRDATAD (TXW, i2s.txw, 32, "transmit FIFO : write pointer") },
    { HRDATAD (RXR, i2s.rxr, 32, "receive FIFO : read pointer") },
    { HRDATAD (RXW, i2s.rxw, 32, "receive FIFO : write pointer") },
    { HRDATAD (NEXT, i2s.next, 32, "next sample of the transmitter") },
    { FLDATAD (NEXTV, i2s.next_v, 0, "the next sample is ready") },
    { FLDATAD (ACTIVE, i2s.active, 0, "the clocks run") },
    { FLDATAD (UNDER, i2s.under, 0, "TXUNDER") },
    { FLDATAD (OVER, i2s.over, 0, "RXOVER") },
    { NULL }
};

MTAB i2s_mod[] = {
    { MTAB_XTD | MTAB_VDV, 0, NULL, "LOOP", &i2s_set, NULL, NULL, "SD_IN = SD_OUT : each slot receives what it sends" },
    { MTAB_XTD | MTAB_VDV, 1, NULL, "NOLOOP", &i2s_set, NULL, NULL, "The receiver gets zeros, or the samples of INFILE" },
    { MTAB_XTD | MTAB_VDV, 2, NULL, "AUDIOCLK", &i2s_set, NULL, NULL, "BCLK from the audio clock (24.576 / 22.5792 MHz)" },
    { MTAB_XTD | MTAB_VDV, 3, NULL, "SYSCLK", &i2s_set, NULL, NULL, "BCLK from SYSCLK, 24 MHz (as the SoC is built)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_NC, 4, NULL, "INFILE", &i2s_set, NULL, NULL,
      "INFILE=path : raw samples for the receiver, in the format of the controller" },
    { MTAB_XTD | MTAB_VDV | MTAB_QUOTE, 5, NULL, "PLAY", &i2s_set, NULL, NULL,
      "PLAY[=\"command\"] : the samples sent go to a player through a pipe ({FORMAT}, {RATE} ; default pacat)" },
    { MTAB_XTD | MTAB_VDV, 6, NULL, "NOPLAY", &i2s_set, NULL, NULL, "No player" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "AUDIO", NULL, NULL, &i2s_show, NULL, "Clock, rate, input and player" },
    { 0 }
};

DEVICE i2s_dev = {
    "I2S", &i2s_unit, i2s_reg, i2s_mod,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, &i2s_reset, NULL, &i2s_attach, &i2s_detach,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
