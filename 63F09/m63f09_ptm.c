/* m63f09_ptm.c: PTM 63F40 (MC6840-compatible timers) of the 63F09 SoC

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

   Source: 63F40.vhd and the chapter "Le PTM 63F40" of the manual.  Two PTM: PTM0 at $FFFED000 (EIRQ21), PTM1 at $FFFED008 (EIRQ20),
   eight bytes each:
     +0 write  CR1 if CR2 bit 0 = 1, else CR3          +1 write CR2, read status (7 IRQ, 2-0 flags of the timers 3, 2, 1)
     +2/+3     timer 1, MSB / LSB  +4/+5 timer 2  +6/+7 timer 3
   Write of an MSB: transfer buffer only.  Write of an LSB: latch <- buffer & byte, flag cleared, the timer is initialised when the mode
   says so (CRx bit 4 = 0).  Read of an MSB: copy of the counter (SNAP), MSB of the copy ; read of an LSB: LSB of the copy, and the flag
   is cleared if it was set at the last read of the status.  Control register: 7 O, 6 IE, 5-3 mode, 2 dual 8 bits, 1 SYSCLK (else the
   C_n input), 0 CR1: hold the three timers, CR2: select CR1, CR3: prescale timer 3 by 8.
   The timers count the falling edges of SYSCLK (24 MHz).  The counter has 19 bits (the 16 visible bits and a divider by 8 for timer 3):
   it is decremented by 8 at each edge, by 1 with the prescaler (reloaded with ...111 then).  When it is 0, the next edge reloads the latch
   and sets the flag.  Continuous modes (000, 010): a flag every N + 1 edges (16 bits), (L + 1)(M + 1) edges (two 8-bit counters).
   Single shot (100, 110): started by a reset, by a write of the latch (both modes: the START toggle), one flag, then the counter runs a
   second time without flag and stops.
   The time is lazy: the state is brought up to date at each access and at the event of the next flag of a timer whose interrupt is enabled.

   Not modelled: the pins (the C_n inputs never toggle, so a timer on C_n never counts ; the gates G_n are held at 0 ; the O outputs are not
   computed), so the frequency and pulse width comparison modes are reduced to what a constant gate gives: modes 101 and 111 give one flag at
   the end of the first count, like a single shot, modes 001 and 011 count without flag.  The one or two SYSCLK edges between a bus write and
   its effect in the RTL.
   A defect of the RTL, fixed in 63F40.vhd on 2026-11-30 (~/cvs/gcc/work_63f09/ptm_setirq_20261130): RELOAD (write of a latch that
   initialises the timer) and the soft reset (CR1 bit 0) forced the toggle SET_IRQ to 0, taken for a new timeout after an odd number of
   timeouts (spurious interrupt after a write of the latch, flag kept by a soft reset).  The simulator gives the corrected behaviour.
*/

#include <string.h>
#include "m63f09_defs.h"

typedef struct {
    uint32 v;                                           /* 19-bit counter */
    int    stage;                                       /* single shot: 0 halted, 1 first count, 2 second count */
    uint8  start_pend;                                  /* START toggled (write of a latch) and not seen yet */
    uint8  edge_pend;                                   /* G_n_OLD = 1 after a reset or a reload: the next edge sees a gate edge */
    uint16 latch;
    uint8  cr;
    uint8  msb_buf;
    uint16 snap;
} ptm_timer_t;

typedef struct {
    ptm_timer_t t[3];
    uint8    status;                                    /* flags 2-0 */
    uint8    pending;                                   /* flags seen at the last read of the status */
    int      line;                                      /* EIRQ number */
    double   frac;                                      /* SYSCLK edges not yet applied */
    double   last;                                      /* sim_gtime of the last update */
    UNIT    *unit;
} ptm_t;

static ptm_t ptm[2];

extern DEVICE ptm0_dev, ptm1_dev;
UNIT ptm0_unit, ptm1_unit;

static int is_held (const ptm_t *p) { return p->t[0].cr & 1; }
static int presc (const ptm_t *p, int i) { return i == 2 && (p->t[2].cr & 1); }
static uint32 step_of (const ptm_t *p, int i) { return presc (p, i) ? 1 : 8; }
static uint32 reload_of (const ptm_t *p, int i) { return ((uint32) p->t[i].latch << 3) | (presc (p, i) ? 7 : 0); }

/* edges until the counter is 0 (the edge after that one reloads and sets the flag) */
static t_uint64 to_zero (const ptm_t *p, int i, uint32 v)
{
    uint32 s = step_of (p, i);

    if (!(p->t[i].cr & 4))
        return v / s;
    {
        uint32 lr = (((uint32) p->t[i].latch & 0xFF) << 3) | (presc (p, i) ? 7 : 0);

        return (t_uint64) ((v & 0x7FF) / s) + (t_uint64) (v >> 11) * (lr / s + 1);
    }
}

/* the counter after n edges, n <= to_zero (v) */
static uint32 count (const ptm_t *p, int i, uint32 v, t_uint64 n)
{
    uint32 s = step_of (p, i), lr, low, msb, unit, lowt;

    if (!(p->t[i].cr & 4))
        return v - (uint32) n * s;
    lr = (((uint32) p->t[i].latch & 0xFF) << 3) | (presc (p, i) ? 7 : 0);
    unit = lr / s + 1;
    low = v & 0x7FF;
    msb = v >> 11;
    lowt = low / s;
    if (n <= lowt)
        return (msb << 11) | (low - (uint32) n * s);
    n -= lowt + 1;
    msb -= 1 + (uint32) (n / unit);
    low = lr - (uint32) (n % unit) * s;
    return (msb << 11) | low;
}

static void set_flag (ptm_t *p, int i)
{
    p->status |= (uint8) (1u << i);
}

/* n SYSCLK edges for timer i */
static void advance_timer (ptm_t *p, int i, t_uint64 n)
{
    ptm_timer_t *t = &p->t[i];
    int mode = (t->cr >> 3) & 7;
    uint32 r = reload_of (p, i);
    t_uint64 z, per;

    if (n == 0)
        return;
    if (is_held (p)) {
        t->v = r;
        return;
    }
    if (!(t->cr & 2))                                   /* C_n clock: the pin never toggles */
        return;
    per = to_zero (p, i, r) + 1;
    if (mode == 0 || mode == 2 || mode == 1 || mode == 3) {
        t->edge_pend = 0;
        z = to_zero (p, i, t->v);
        if (n <= z) {
            t->v = count (p, i, t->v, n);
            return;
        }
        n -= z + 1;
        t->v = r;
        if (mode == 0 || mode == 2) {
            set_flag (p, i);
        }
        t->v = count (p, i, r, n % per);
        return;
    }
    /* single shot (100, 110) and the comparison modes with a constant gate (101, 111) */
    while (n) {
        if (t->stage <= 1 && (t->edge_pend || t->start_pend)) {
            t->edge_pend = t->start_pend = 0;           /* COUNTER_INIT: the flag is cleared */
            p->status &= (uint8) ~(1u << i);
            t->stage = 1;
            n--;                                        /* the edge that starts does not count */
            continue;
        }
        if (t->stage == 0)
            return;
        z = to_zero (p, i, t->v);
        if (n <= z) {
            t->v = count (p, i, t->v, n);
            return;
        }
        n -= z + 1;
        t->v = r;
        if (t->stage == 1) {
            set_flag (p, i);
            t->stage = 2;
        } else
            t->stage = 0;
    }
}

/* edges until timer i sets its flag, 0 if never (without a bus access) */
static t_uint64 next_flag (const ptm_t *p, int i)
{
    const ptm_timer_t *t = &p->t[i];
    int mode = (t->cr >> 3) & 7;

    if (is_held (p) || !(t->cr & 2))
        return 0;
    if (mode == 0 || mode == 2)
        return to_zero (p, i, t->v) + 1;
    if (mode == 4 || mode == 6 || mode == 5 || mode == 7) {
        if (t->stage <= 1 && (t->edge_pend || t->start_pend))
            return 1 + to_zero (p, i, t->v) + 1;
        if (t->stage == 1)
            return to_zero (p, i, t->v) + 1;
    }
    return 0;
}

static void update_irq (ptm_t *p)
{
    int i, lvl = 0;

    for (i = 0; i < 3; i++)
        if ((p->status >> i) & 1 && (p->t[i].cr & 0x40))
            lvl = 1;
    m63f09_irq (M63_LINE_EIRQ + p->line, lvl);
}

/* brings the three timers to the present time */
static void ptm_sync (ptm_t *p)
{
    double now = m63f09_ptime ();
    t_uint64 n;
    int i;

    p->frac += (now - p->last) * (double) M63_SYSCLK_HZ / (double) m63f09_cpu_hz;
    p->last = now;
    if (p->frac < 1.0)
        return;
    n = (t_uint64) p->frac;
    p->frac -= (double) n;
    for (i = 0; i < 3; i++)
        advance_timer (p, i, n);
}

static void ptm_schedule (ptm_t *p)
{
    t_uint64 best = 0, e;
    int i;
    double cyc;

    sim_cancel (p->unit);
    for (i = 0; i < 3; i++)
        if ((p->t[i].cr & 0x40) && !((p->status >> i) & 1) && (e = next_flag (p, i)) && (!best || e < best))
            best = e;
    if (!best)
        return;
    cyc = ((double) best - p->frac) * (double) m63f09_cpu_hz / (double) M63_SYSCLK_HZ;
    sim_activate (p->unit, cyc < 1.0 ? 1 : (int32) (cyc + 0.999));
}

static t_stat ptm_svc (UNIT *uptr)
{
    ptm_t *p = &ptm[uptr == &ptm1_unit];

    ptm_sync (p);
    update_irq (p);
    ptm_schedule (p);
    return SCPE_OK;
}

static void reload_timer (ptm_t *p, int i)
{
    ptm_timer_t *t = &p->t[i];

    t->v = reload_of (p, i);
    t->stage = 0;
    t->edge_pend = 1;
    t->start_pend = 0;
}

static int ptm_rd (void *ctx, uint32 off, uint8 *val)
{
    ptm_t *p = (ptm_t *) ctx;
    int i;

    ptm_sync (p);
    if (off == 0)
        *val = 0;
    else if (off == 1) {
        int irq = 0;

        for (i = 0; i < 3; i++)
            if ((p->status >> i) & 1 && (p->t[i].cr & 0x40))
                irq = 1;
        *val = (uint8) (p->status | (irq ? 0x80 : 0));
        p->pending = p->status & 7;
    } else {
        i = (int) (off - 2) / 2;
        if (!(off & 1)) {
            p->t[i].snap = (uint16) ((is_held (p) ? reload_of (p, i) : p->t[i].v) >> 3);
            *val = (uint8) (p->t[i].snap >> 8);
        } else {
            *val = (uint8) p->t[i].snap;
            if ((p->pending >> i) & 1) {
                p->pending &= (uint8) ~(1u << i);
                p->status &= (uint8) ~(1u << i);
            }
        }
    }
    update_irq (p);
    ptm_schedule (p);
    return 0;
}

static int ptm_wr (void *ctx, uint32 off, uint8 val)
{
    ptm_t *p = (ptm_t *) ctx;
    int i;

    ptm_sync (p);
    if (off == 0) {
        if (p->t[1].cr & 1) {
            p->t[0].cr = val;
            if (val & 1) {                              /* soft reset of the three timers, flags cleared */
                p->status = 0;
                for (i = 0; i < 3; i++)
                    reload_timer (p, i);
                p->status = 0;
            }
        } else
            p->t[2].cr = val;
    } else if (off == 1)
        p->t[1].cr = val;
    else {
        i = (int) (off - 2) / 2;
        if (!(off & 1))
            p->t[i].msb_buf = val;
        else {
            ptm_timer_t *t = &p->t[i];

            t->latch = (uint16) ((t->msb_buf << 8) | val);
            p->status &= (uint8) ~(1u << i);
            t->start_pend = 1;
            if (!(t->cr & 0x10))
                reload_timer (p, i);
        }
    }
    update_irq (p);
    ptm_schedule (p);
    return 0;
}

static t_stat ptm_reset (DEVICE *dptr)
{
    int k = (dptr == &ptm1_dev), i;
    ptm_t *p = &ptm[k];

    memset (p, 0, sizeof (*p));
    p->line = k ? 20 : 21;
    p->unit = k ? &ptm1_unit : &ptm0_unit;
    p->last = m63f09_ptime ();
    for (i = 0; i < 3; i++) {
        p->t[i].latch = 0xFFFF;
        p->t[i].msb_buf = 0xFF;
        p->t[i].v = 0xFFFFu << 3;
        p->t[i].edge_pend = 1;
    }
    sim_cancel (p->unit);
    m63f09_irq (M63_LINE_EIRQ + p->line, 0);
    m63f09_io_register (k ? 0xFFFFED008ULL : 0xFFFFED000ULL, 8, ptm_rd, ptm_wr, p, k ? &ptm1_dev : &ptm0_dev);
    return SCPE_OK;
}

UNIT ptm0_unit = { UDATA (&ptm_svc, 0, 0) };
UNIT ptm1_unit = { UDATA (&ptm_svc, 0, 0) };

REG ptm0_reg[] = {
    { HRDATAD (STATUS, ptm[0].status, 8, "flags of the timers 3, 2, 1") },
    { HRDATAD (CR1, ptm[0].t[0].cr, 8, "control register 1") },
    { HRDATAD (CR2, ptm[0].t[1].cr, 8, "control register 2") },
    { HRDATAD (CR3, ptm[0].t[2].cr, 8, "control register 3") },
    { HRDATAD (LATCH1, ptm[0].t[0].latch, 16, "latch 1") },
    { HRDATAD (LATCH2, ptm[0].t[1].latch, 16, "latch 2") },
    { HRDATAD (LATCH3, ptm[0].t[2].latch, 16, "latch 3") },
    { NULL }
};

REG ptm1_reg[] = {
    { HRDATAD (STATUS, ptm[1].status, 8, "flags of the timers 3, 2, 1") },
    { HRDATAD (CR1, ptm[1].t[0].cr, 8, "control register 1") },
    { HRDATAD (CR2, ptm[1].t[1].cr, 8, "control register 2") },
    { HRDATAD (CR3, ptm[1].t[2].cr, 8, "control register 3") },
    { HRDATAD (LATCH1, ptm[1].t[0].latch, 16, "latch 1") },
    { HRDATAD (LATCH2, ptm[1].t[1].latch, 16, "latch 2") },
    { HRDATAD (LATCH3, ptm[1].t[2].latch, 16, "latch 3") },
    { NULL }
};

DEVICE ptm0_dev = {
    "PTM0", &ptm0_unit, ptm0_reg, NULL,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, &ptm_reset, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};

DEVICE ptm1_dev = {
    "PTM1", &ptm1_unit, ptm1_reg, NULL,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, &ptm_reset, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
