/* m63f09_pq.c: parity engine 63F67 of the companion (RAID 5 and 6)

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

   Source: 63F67.vhd and the chapter "Le calcul de parite 63F67" of the manual.  Slot 9 of the companion, interrupt source 8.
   From 1 to 16 buffers of lines of 64 bytes, two linear combinations A = a0.S0 + a1.S1 + ... and B = b0.S0 + ... in GF(2^8),
   polynomial $11D, are written (or only tested for zero).  Registers : 0 ID, 1 CTRL (0 start, 1 abort, 2 check only, 4 A, 5 B),
   2 STATUS (0 busy, 1 done, write 1 to clear, 2 A not zero, 3 B not zero, 4 refused, 5 aborted), 3 IRQ_EN, 4 NSRC, 5 LINES,
   6 DST_A, 7 DST_B, 16-31 sources, 32-47 coefficients ; addresses are line numbers (byte address / 64).
   Not modelled : the progress of the accesses (the whole computation is done at its end, after a time proportional to the work)
   and the collisions with the other masters.  A buffer out of the memory reads $FF and is counted in slot 15.
*/

#include <string.h>
#include "m63f09_defs.h"

#define PQ_ID           0x50513637u
#define PQ_IRQ          8                               /* source of the interrupt of the companion */
#define PQ_LINE         64
#define ST_BUSY         0x01u
#define ST_DONE         0x02u
#define ST_NZ_A         0x04u
#define ST_NZ_B         0x08u
#define ST_REFUSED      0x10u
#define ST_ABORTED      0x20u

static struct {
    uint32 status, irq_en, nsrc, lines, dst_a, dst_b, ctrl;
    uint32 src[16], coef[16];
} pq;

extern DEVICE pq_dev;
UNIT pq_unit;

static void pq_irq (void)
{
    m63f09_comp_irq (PQ_IRQ, (pq.status & ST_DONE) && pq.irq_en);
}

static uint8 gf_mul (uint8 c, uint8 d)
{
    uint8 r = 0;

    while (c) {
        if (c & 1)
            r ^= d;
        c >>= 1;
        d = (uint8) ((d << 1) ^ ((d & 0x80) ? 0x1D : 0));
    }
    return r;
}

static t_stat pq_svc (UNIT *uptr)
{
    uint32 line, i, k;
    uint8 in[PQ_LINE], a[PQ_LINE], b[PQ_LINE];

    for (line = 0; line < pq.lines; line++) {
        memset (a, 0, sizeof (a));
        memset (b, 0, sizeof (b));
        for (i = 0; i < pq.nsrc; i++) {
            m63f09_comp_dma_rd (M63F09_IOM_PQ, ((t_uint64) pq.src[i] + line) * PQ_LINE, in, PQ_LINE);
            for (k = 0; k < PQ_LINE; k++) {
                a[k] ^= gf_mul ((uint8) pq.coef[i], in[k]);
                b[k] ^= gf_mul ((uint8) (pq.coef[i] >> 8), in[k]);
            }
        }
        for (k = 0; k < PQ_LINE; k++) {
            if (a[k] && (pq.ctrl & 0x10))
                pq.status |= ST_NZ_A;
            if (b[k] && (pq.ctrl & 0x20))
                pq.status |= ST_NZ_B;
        }
        if (!(pq.ctrl & 0x04)) {
            if (pq.ctrl & 0x10)
                m63f09_comp_dma_wr (M63F09_IOM_PQ, ((t_uint64) pq.dst_a + line) * PQ_LINE, a, PQ_LINE);
            if (pq.ctrl & 0x20)
                m63f09_comp_dma_wr (M63F09_IOM_PQ, ((t_uint64) pq.dst_b + line) * PQ_LINE, b, PQ_LINE);
        }
    }
    pq.status = (pq.status & ~ST_BUSY) | ST_DONE;
    pq_irq ();
    return SCPE_OK;
}

/* The duration : about 2 n + 3 cycles of the 100 MHz of the companion for a line of n sources (1111 for 64 lines of 7 in the
   bench of the VHDL) */
static void pq_start (uint32 ctrl)
{
    double cycles;

    pq.status = 0;
    pq.ctrl = ctrl;
    if (pq.nsrc == 0 || pq.nsrc > 16 || pq.lines == 0 || !(ctrl & 0x30)) {
        pq.status = ST_REFUSED | ST_DONE;
        pq_irq ();
        return;
    }
    pq.status = ST_BUSY;
    pq_irq ();
    cycles = (double) pq.lines * (2 * pq.nsrc + 3) * (double) m63f09_cpu_hz / 1e8;
    sim_activate (&pq_unit, cycles > 2.0e9 ? 2000000000 : (int32) cycles + 1);
}

static uint32 pq_rd (int reg, int hi)
{
    if (reg >= 32 && reg < 48)
        return pq.coef[reg - 32];
    if (reg >= 16 && reg < 32)
        return pq.src[reg - 16];
    switch (reg) {
    case 0: return PQ_ID;
    case 2: return pq.status;
    case 3: return pq.irq_en;
    case 4: return pq.nsrc;
    case 5: return pq.lines;
    case 6: return pq.dst_a;
    case 7: return pq.dst_b;
    default: return 0;
    }
}

static void pq_wr (int reg, int hi, uint32 v)
{
    if (reg == 2 && (v & ST_DONE))
        pq.status &= ~ST_DONE;
    if (reg == 3)
        pq.irq_en = v & 1;
    if (reg == 2 || reg == 3) {
        pq_irq ();
        return;
    }
    if (reg == 1 && (v & 2)) {                          /* abort */
        if (pq.status & ST_BUSY) {
            sim_cancel (&pq_unit);
            pq.status = ST_ABORTED | ST_DONE;
            pq_irq ();
        }
        return;
    }
    if (pq.status & ST_BUSY)                            /* the other registers must not change */
        return;
    if (reg >= 32 && reg < 48)
        pq.coef[reg - 32] = v & 0xFFFF;
    else if (reg >= 16 && reg < 32)
        pq.src[reg - 16] = v & 0x3FFFFFFF;
    else if (reg == 1 && (v & 1))
        pq_start (v);
    else if (reg == 4)
        pq.nsrc = v & 0x1F;
    else if (reg == 5)
        pq.lines = v & 0xFFFFFF;
    else if (reg == 6)
        pq.dst_a = v & 0x3FFFFFFF;
    else if (reg == 7)
        pq.dst_b = v & 0x3FFFFFFF;
}

/* reset of the link : the engine stops, the parameters stay */
static void pq_hw_reset (void)
{
    sim_cancel (&pq_unit);
    pq.status = pq.irq_en = 0;
}

static const m63f09_comp_slot_t pq_slot = { pq_rd, pq_wr, pq_hw_reset, 0 };

static t_stat pq_reset (DEVICE *dptr)
{
    m63f09_comp_slot (9, &pq_slot);
    pq_hw_reset ();
    memset (&pq, 0, sizeof (pq));
    return SCPE_OK;
}

static const char *pq_description (DEVICE *dptr)
{
    return "parity engine 63F67 of the companion";
}

UNIT pq_unit = { UDATA (&pq_svc, 0, 0) };

REG pq_reg[] = {
    { HRDATAD (STATUS, pq.status, 8, "status") },
    { HRDATAD (IRQEN, pq.irq_en, 1, "interrupt enable") },
    { DRDATAD (NSRC, pq.nsrc, 5, "number of sources") },
    { DRDATAD (LINES, pq.lines, 24, "lines of 64 bytes") },
    { HRDATAD (DSTA, pq.dst_a, 30, "line of A") },
    { HRDATAD (DSTB, pq.dst_b, 30, "line of B") },
    { BRDATAD (SRC, pq.src, 16, 30, 16, "lines of the sources") },
    { BRDATAD (COEF, pq.coef, 16, 16, 16, "coefficients of the sources") },
    { NULL }
};

DEVICE pq_dev = {
    "PQ", &pq_unit, pq_reg, NULL,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, &pq_reset, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, &pq_description
};
