/* m63f09_pia.c: the five PIA 63F21 of the 63F09 SoC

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

   Source: 63F21.vhd (half a MC6821 : one port of 8 bits, C1 input, C2 input or output) and the chapter "Le PIA 63F21" of the
   manual.  PIA n at $FFFEF000 + 2n (two bytes), interrupts EIRQ19, 18, 17, 16 and 8.
     +0  data register (control bit 2 = 1 : output bits read the data register, input bits the pins ; a read acknowledges the two
         flags) or data direction register (bit 2 = 0, a 1 is an output)
     +1  control : 7 IRQ1 flag, 6 IRQ2 flag (0 when C2 is an output), 5-3 C2 (0xy : input, y = active rising edge, x = interrupt ;
         100 handshake : a read of the data register clears C2, an active edge of C1 sets it ; 101 pulse : C2 low one cycle after
         a read ; 110 : C2 = 0 ; 111 : C2 = 1), 2 data / DDR, 1 active edge of C1 (1 rising), 0 interrupt of C1.
   Interrupt : (IRQ1 and CR0) or (IRQ2 and CR3 and not CR5).
   The pins are driven from the SCP: SET PIAn PINS=hex (levels of the inputs, $FF after the start : pulled up), SET PIAn C1=0|1,
   SET PIAn C2=0|1 (C2 when it is an input).  Registers OUT (levels of the output pins), C2OUT, PULSES (pulses of mode 101).
   Not modelled: the two or three SYSCLK edges of the synchronisation of C1 and C2 (the flag is set at once), the pulse of mode 101
   (C2 stays 1, the pulses are counted).
*/

#include <string.h>
#include "m63f09_defs.h"

#define NPIA    5

typedef struct {
    uint8  ddr, data, ctrl;
    uint8  pins;                                        /* levels driven on the pins from outside */
    uint8  c1, c2in, c2out;
    uint8  irq1, irq2;
    uint8  out;                                         /* levels of the output pins (copy for the SCP) */
    uint32 pulses;
} pia_t;

static pia_t pia[NPIA];
static const int pia_line[NPIA] = { 19, 18, 17, 16, 8 };

extern DEVICE pia_dev;
UNIT pia_unit[NPIA];

static void pia_update (int k)
{
    pia_t *p = &pia[k];
    int lvl = (p->irq1 && (p->ctrl & 0x01)) || (p->irq2 && (p->ctrl & 0x08) && !(p->ctrl & 0x20));

    p->out = (uint8) (p->data & p->ddr);
    m63f09_irq (M63_LINE_EIRQ + pia_line[k], lvl);
}

static int pia_rd (void *ctx, uint32 off, uint8 *val)
{
    pia_t *p = (pia_t *) ctx;
    int k = (int) (p - pia);

    if (off & 1) {
        *val = (uint8) ((p->irq1 << 7) | ((p->irq2 && !(p->ctrl & 0x20)) << 6) | p->ctrl);
        return 0;
    }
    if (!(p->ctrl & 0x04)) {
        *val = p->ddr;
        return 0;
    }
    *val = (uint8) ((p->data & p->ddr) | (p->pins & ~p->ddr));
    p->irq1 = p->irq2 = 0;                              /* a read of the data register acknowledges both flags */
    switch ((p->ctrl >> 3) & 7) {
    case 4:
        p->c2out = 0;                                   /* handshake: the read clears C2 */
        break;
    case 5:
        p->pulses++;                                    /* pulse: C2 low for one cycle */
        break;
    default:
        break;
    }
    pia_update (k);
    return 0;
}

static int pia_wr (void *ctx, uint32 off, uint8 val)
{
    pia_t *p = (pia_t *) ctx;
    int k = (int) (p - pia);

    if (off & 1) {
        p->ctrl = (uint8) (val & 0x3F);
        switch ((p->ctrl >> 3) & 7) {
        case 5:
        case 7:
            p->c2out = 1;
            break;
        case 6:
            p->c2out = 0;
            break;
        default:
            break;
        }
    } else if (p->ctrl & 0x04)
        p->data = val;
    else
        p->ddr = val;
    pia_update (k);
    return 0;
}

/* A level on C1 or C2 (input) from outside */
static void pia_c1 (int k, int level)
{
    pia_t *p = &pia[k];

    level = level != 0;
    if (level == p->c1)
        return;
    p->c1 = (uint8) level;
    if (level == ((p->ctrl >> 1) & 1)) {                /* active transition */
        p->irq1 = 1;
        if (((p->ctrl >> 3) & 7) == 4)
            p->c2out = 1;                               /* handshake: an active edge of C1 sets C2 */
    }
    pia_update (k);
}

static void pia_c2 (int k, int level)
{
    pia_t *p = &pia[k];

    level = level != 0;
    if (level == p->c2in)
        return;
    p->c2in = (uint8) level;
    if (!(p->ctrl & 0x20) && level == ((p->ctrl >> 4) & 1))
        p->irq2 = 1;
    pia_update (k);
}

static t_stat pia_reset (DEVICE *dptr)
{
    int k;

    for (k = 0; k < NPIA; k++) {
        pia_t *p = &pia[k];

        p->ddr = p->data = p->ctrl = 0;                 /* the pins (outside) keep their levels */
        p->c2out = 0;
        p->irq1 = p->irq2 = 0;
        p->pulses = 0;
        pia_update (k);
        m63f09_io_register (0xFFFFEF000ULL + 2 * (t_uint64) k, 2, pia_rd, pia_wr, p, &pia_dev);
    }
    return SCPE_OK;
}

static t_stat pia_set_pin (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    int k = (int) (uptr - pia_unit);
    t_stat r;
    t_value v;

    if (!cptr || k < 0 || k >= NPIA)
        return SCPE_ARG;
    v = get_uint (cptr, val == 0 ? 16 : 10, val == 0 ? 0xFF : 1, &r);
    if (r != SCPE_OK)
        return r;
    if (val == 0) {
        pia[k].pins = (uint8) v;
        pia_update (k);
    } else if (val == 1)
        pia_c1 (k, (int) v);
    else
        pia_c2 (k, (int) v);
    return SCPE_OK;
}

static t_stat pia_show (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    pia_t *p = &pia[uptr - pia_unit];

    fprintf (st, "DDR %02X, data %02X, control %02X, pins %02X, C1 %d, C2 %d%s", p->ddr, p->data,
             (unsigned) ((p->irq1 << 7) | (p->irq2 << 6) | p->ctrl), p->pins, p->c1,
             (p->ctrl & 0x20) ? p->c2out : p->c2in, (p->ctrl & 0x20) ? " (output)" : "");
    fputc ('\n', st);
    return SCPE_OK;
}

static int32 pia_initialised = 0;

UNIT pia_unit[NPIA] = {
    { UDATA (NULL, 0, 0) }, { UDATA (NULL, 0, 0) }, { UDATA (NULL, 0, 0) }, { UDATA (NULL, 0, 0) }, { UDATA (NULL, 0, 0) }
};

#define PIA_REGS(n) \
    { HRDATAD (DDR##n, pia[n].ddr, 8, "data direction register of PIA " #n) }, \
    { HRDATAD (DATA##n, pia[n].data, 8, "data register of PIA " #n) }, \
    { HRDATAD (CTRL##n, pia[n].ctrl, 6, "control register (bits 5-0) of PIA " #n) }, \
    { HRDATAD (PINS##n, pia[n].pins, 8, "levels driven on the pins of PIA " #n) }, \
    { HRDATAD (OUT##n, pia[n].out, 8, "levels of the output pins of PIA " #n), REG_RO }, \
    { FLDATAD (IRQ1_##n, pia[n].irq1, 0, "flag of C1 of PIA " #n) }, \
    { FLDATAD (IRQ2_##n, pia[n].irq2, 0, "flag of C2 of PIA " #n) }, \
    { FLDATAD (C2OUT##n, pia[n].c2out, 0, "C2 of PIA " #n " as an output") }, \
    { DRDATAD (PULSES##n, pia[n].pulses, 32, "pulses of C2 (mode 101) of PIA " #n), REG_RO }

REG pia_reg[] = {
    PIA_REGS (0), PIA_REGS (1), PIA_REGS (2), PIA_REGS (3), PIA_REGS (4),
    { NULL }
};

MTAB pia_mod[] = {
    { MTAB_XTD | MTAB_VUN | MTAB_NMO, 0, "STATE", "PINS", &pia_set_pin, &pia_show, NULL, "PINS=hex : levels of the input pins" },
    { MTAB_XTD | MTAB_VUN | MTAB_NMO, 1, NULL, "C1", &pia_set_pin, NULL, NULL, "C1=0|1 : level of C1" },
    { MTAB_XTD | MTAB_VUN | MTAB_NMO, 2, NULL, "C2", &pia_set_pin, NULL, NULL, "C2=0|1 : level of C2 (input)" },
    { 0 }
};

static t_stat pia_init (DEVICE *dptr)
{
    int k;

    if (!pia_initialised) {                             /* the pins are pulled up, C1 low, C2 high (pulled up) */
        for (k = 0; k < NPIA; k++) {
            pia[k].pins = 0xFF;
            pia[k].c1 = 0;
            pia[k].c2in = 1;
        }
        pia_initialised = 1;
    }
    return pia_reset (dptr);
}

DEVICE pia_dev = {
    "PIA", pia_unit, pia_reg, pia_mod,
    NPIA, 16, 8, 1, 16, 8,
    NULL, NULL, &pia_init, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
