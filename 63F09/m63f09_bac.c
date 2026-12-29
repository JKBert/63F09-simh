/* m63f09_bac.c: BAC 63F81 of the 63F09 SoC (start and stop of the cores, routing of the interrupts, bus lock, core speed)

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

   Source: 63F81.vhd (BAC_63F81) and the chapter "Le BAC 63F81" of the manual.  Registers at $FFFEA000 (32 bytes decoded, A(4:0)):
     +0      configuration: bit n starts core n (1) or stops it (0).  Reset $01.  A write that names no existing core is refused ;
             the writer never changes its own bit ; the bits of the cores that do not exist read 0.
     +1      read: the mask of the core that reads (its own bit only).
     +2      NMI, +3 IRQ, +4 FIRQ, +5+n EIRQn: assignment masks (reset $FF, all 8 bits kept as written).
     +29     read: number of cores (7-4), shared FPU (3), number of the core that reads (2-0) ; 0 with one core.
     +30     divider N of the tick clock, 3..128 (other values ignored), reset 3: the cores run at 300 / N MHz.
     +31     read: (300 + N / 2) / N, the frequency of the cores in MHz.
     +38     interrupts between cores, bit n = core n.  Read: the pending requests.  Write: a 1 in the bit of another core raises its
             request, a 1 in the writer's own bit acknowledges it, a 0 does nothing.  A request pulls the EIRQ14 of its core (it does
             not go through the assignment register of EIRQ14) ; a stopped core keeps it.  0 with one core.
   SLEEP (draft ~/cvs/gcc/work_63f09/sleep_20261126/SLEEP.md, addresses PROVISIONAL, the decoding of the BAC widened to 64 bytes, A(5:0)):
     +32     SLEEP_MODE: 1-0 the mode of the next sleep (0 none, 1 clocks of the cores, 2 all the clocks of the generator, 3 the generator
             stopped), 2 KEEP_ETH (mode 2: the 50 MHz of Ethernet kept).  Back to 0 at the wake-up (a sleep is asked for each time).
     +33     read: SLEEP_STATUS, 7 = a sleep ended since the last read (cleared by the read), 1-0 its mode.
     +34-35  WAKE_MASK (MSB first), reset $FF7F, and +36-37 WAKE_CAUSE (a write of 1 clears the bit), same bits: 15-8 EXT_EIRQ7..0,
             6 wake timer, 5 PS/2 clock, 4 ACIA0 RX start bit, 3 ACIA1 RX start bit, 2 FIRQ_n, 1 IRQ_n, 0 NMI_n (pins) ; bit 7 of
             WAKE_MASK is TDIV, the unit of WAKE_TIMER (0: a period of EXTAL, 41.7 ns, 179 s at most ; 1: EXTAL / 24000 = 1 ms, 49.7
             days at most), taken at the load of the timer ; bit 7 of WAKE_CAUSE reads 0.
     +40-43  WAKE_TIMER (MSB first, the write of +43 loads it): units of TDIV left, counts in every state, 0 = stopped.
             At 0 the bit 6 of WAKE_CAUSE is set (awake or not).  EIRQ14 is asserted while WAKE_CAUSE is not 0.
   The SoC sleeps when SLEEP_MODE is not 0, every started core is in SYNC or CWAI without an interrupt that wakes it, the DMA and the
   context transfers are idle and no interrupt line is active (EIRQ14 included: WAKE_CAUSE must be cleared before).  Wake-up: in mode 1
   every interrupt line, in modes 2 and 3 only the sources of WAKE_MASK.  VHDL: ~/cvs/gcc/work_63f09/sleep_vhdl_20261130 (private).  Modes 2 and 3 freeze the peripherals (their events and their time base: PTM, watchdog, ACIAs) ; a character
   received by ACIA0 during them wakes the SoC (if bit 4 is set) and is lost.  Mode 3 adds the relock of the generator (SET BAC RELOCK=us,
   100 us by default, to be checked).  The wake-up sets the bits of WAKE_CAUSE of the sources that ended the sleep, so EIRQ14 ends the
   SYNC / CWAI of the cores (a sleep of mode 1 ended by another line: WAKE_CAUSE stays 0, that line does it).  The pins NMI_n,
   IRQ_n, FIRQ_n and EXT_EIRQ_n can be driven by SET BAC ASSERT=name / RELEASE=name (NMI, IRQ, FIRQ, EIRQn).
   The interrupt routing (63F81.vhd of 2026-12-03): an active line goes to a core that is started AND authorised by the mask, the
   first one after the last core chosen for this line (each line has its own memory, 0 after the reset).  The choice is made again
   when a mask or the configuration changes: a core that is no more a candidate loses the line, which goes to the next one ; without
   any candidate it goes to no core and waits.  The chosen core sees the level until the line is released.

   Not modelled: the arbitration of the byte bus (the cores of the simulator are interleaved instruction by instruction, see sim_instr),
   the delay of the resynchronisation of the lines, the 1.5 us of a change of speed (the cores do not stop), the HALT and DMA_BREQ inputs,
   the remote clock of the MMU of a stopped core (the registers of any MMU are writable at any time).
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"

#define BAC_BASE    0xFFFFEA000ULL
#define NLINES      27                                  /* the lines of m63f09_set_line: 0 FIRQ, 1 IRQ, 2+i EIRQi, 26 NMI */

static struct {
    uint8 config;
    uint8 mask[NLINES];                                 /* indexed by the register: 0 NMI, 1 IRQ, 2 FIRQ, 3+n EIRQn */
    uint8 speed;
    uint8 level[NLINES];                                /* level asked by the devices, by line */
    uint8 target[NLINES];                               /* core that sees the line while it is active */
    uint8 sel[NLINES];                                  /* 1 : the line is routed to target (IRQ_SEL_V) */
    uint8 last[NLINES];                                 /* SIGNAL_LAST_INTERRUPTED_CPU */
    int   lock;                                         /* core that holds LOCK, or -1 */
    uint8  ipi;                                         /* +38 : pending requests between cores */
} bac;

/* SLEEP */
#define WK_NMI      0x0001
#define WK_IRQ      0x0002
#define WK_FIRQ     0x0004
#define WK_ACIA1    0x0008
#define WK_ACIA0    0x0010
#define WK_PS2      0x0020
#define WK_TIMER    0x0040
#define WK_EXT(i)   (0x0100u << (i))
#define WK_VALID    0xFF7F
#define WK_TDIV     0x0080                              /* WAKE_MASK only: unit of the wake timer */
#define SLEEP_LINE  (M63_LINE_EIRQ + 14)                /* EIRQ14, free in SoC.vhd */
#define MAXFROZEN   16

static struct {
    uint8  mode, status, smode;                         /* SLEEP_MODE, SLEEP_STATUS, mode of the sleep in progress */
    uint16 mask, cause;
    uint32 timer;                                       /* WAKE_TIMER as written */
    uint8  tstage[4];                                   /* bytes 0-2 staged */
    double tstart;                                      /* sim_gtime of the load, the timer runs while trun */
    int    trun;
    int    state;                                       /* 0 awake, 1 asleep, 2 relock of the generator (mode 3) */
    double sstart, frozen;                              /* start of the freeze, total time frozen before */
    int    relock_us;
    UNIT  *fu[MAXFROZEN];
    int32  ft[MAXFROZEN];
    int    nf;
    uint32 sleeps;
    int    tdiv;                                        /* TDIV at the load of the timer */
} slp = { 0, 0, 0, WK_VALID, 0, 0, { 0 }, 0, 0, 0, 0, 0, 100 };

extern UNIT bac_units[2];
extern UNIT acia0_units[2], dma_unit, mmu_unit[];
extern DEVICE cpu_dev, bac_dev;

int m63f09_ncores = 2;                                  /* NCPUS of SoC.vhd */
__thread int m63f09_cur = 0;                            /* the core that executes (the bus master seen by the devices) */
t_uint64 m63f09_cpu_hz_base = 100000000ULL;             /* SET CPU FREQ: the clock for N = 3 */

/* register index of a line of m63f09_set_line */
static int reg_of_line (int line)
{
    if (line == M63_LINE_NMI)
        return 0;
    if (line == M63_LINE_IRQ)
        return 1;
    if (line == M63_LINE_FIRQ)
        return 2;
    return 3 + line - M63_LINE_EIRQ;
}

static uint8 cpu_mask (void)
{
    return (uint8) ((1u << m63f09_ncores) - 1);
}

int m63f09_bac_started (int k)
{
    return (bac.config >> k) & 1;
}

void m63f09_bac_apply_speed (void)
{
    m63f09_cpu_hz = m63f09_cpu_hz_base * 3 / bac.speed;
}

static int candidate (int line, int k)
{
    return m63f09_bac_started (k) && ((bac.mask[reg_of_line (line)] >> k) & 1);
}

/* The line of core k, routed or released.  EIRQ14 is also pulled by the request of another core. */
static void drive (int k, int line, int level)
{
    if (line == SLEEP_LINE && ((bac.ipi >> k) & 1))
        level = 1;
    m63f09_set_line (&m63f09_cores[k], line, level);
}

/* The core of an active line, chosen again when its core is no more a candidate */
static void route (int line)
{
    int i;

    if (bac.sel[line]) {
        if (bac.level[line] && candidate (line, bac.target[line]))
            return;
        bac.sel[line] = 0;
        drive (bac.target[line], line, 0);
    }
    if (!bac.level[line])
        return;
    for (i = 1; i <= m63f09_ncores; i++) {
        int id = (bac.last[line] + i) % m63f09_ncores;

        if (candidate (line, id)) {
            bac.last[line] = bac.target[line] = (uint8) id;
            bac.sel[line] = 1;
            drive (id, line, 1);
            return;
        }
    }
}

static void route_all (void)
{
    int i;

    for (i = 0; i < NLINES; i++)
        route (i);
    m63f09_sleep_check ();
}

/* A write to +38 by the core which has the bus */
static void ipi_wr (uint8 val)
{
    uint8 own = (uint8) (1u << m63f09_cur);
    int k;

    bac.ipi = (uint8) ((bac.ipi | (val & cpu_mask () & ~own)) & ~(val & own));
    for (k = 0; k < m63f09_ncores; k++)
        drive (k, SLEEP_LINE, bac.sel[SLEEP_LINE] && bac.level[SLEEP_LINE] && bac.target[SLEEP_LINE] == k);
}

/* A device asks for a line (1) or releases it (0) */
void m63f09_irq (int line, int level)
{
    level = level != 0;
    if (bac.level[line] == level)
        return;
    bac.level[line] = (uint8) level;
    route (line);
    if (level)
        m63f09_sleep_check ();
}

/* LOCK / UNLOCK: the other cores do not run while a core holds the lock (sim_instr) */
void m63f09_bac_lock (const m63f09_core_t *c, int on)
{
    int k = c->id;
    int mt = m63f09_mt_active && !m63f09_mt_held;

    if (mt)
        m63f09_mt_bus_begin (k);                        /* several host threads : the others stop */
    if (on)
        bac.lock = k;
    else if (bac.lock == k)
        bac.lock = -1;
    if (mt)
        m63f09_mt_bus_end (k, bac.lock == k);
}

int m63f09_bac_lock_owner (void)
{
    return bac.lock;
}

/* SLEEP ------------------------------------------------------------------------------------------------------------ */

static double cycles_per_extal (void)
{
    return (double) m63f09_cpu_hz / (double) M63_SYSCLK_HZ * (slp.tdiv ? 24000.0 : 1.0);   /* EXTAL = SYSCLK = 24 MHz */
}

static uint32 timer_left (void)
{
    double n;

    if (!slp.trun)
        return 0;
    n = (sim_gtime () - slp.tstart) / cycles_per_extal ();
    return n >= (double) slp.timer ? 0 : slp.timer - (uint32) n;
}

static void timer_schedule (void)
{
    double c = (double) timer_left () * cycles_per_extal ();

    sim_cancel (&bac_units[0]);
    if (slp.trun)
        sim_activate (&bac_units[0], c < 1.0 ? 1 : (c > 2.0e9 ? 2000000000 : (int32) (c + 0.5)));
}

/* The time of the peripherals: the time of the system without the time frozen by the sleeps of mode 2 and 3 */
double m63f09_ptime (void)
{
    double t = sim_gtime () - slp.frozen;

    if (slp.state && slp.smode >= 2)
        t -= sim_gtime () - slp.sstart;
    return t;
}

static void freeze (void)
{
    DEVICE *d;
    int i, j;

    slp.nf = 0;
    for (i = 0; (d = sim_devices[i]) != NULL; i++) {
        if (d == &cpu_dev || d == &bac_dev)
            continue;
        for (j = 0; j < (int) d->numunits; j++) {
            UNIT *u = &d->units[j];

            if (u == &acia0_units[1] || !sim_is_active (u) || slp.nf >= MAXFROZEN)
                continue;                               /* the keyboard of ACIA0 is the wake source "start bit" */
            slp.fu[slp.nf] = u;
            slp.ft[slp.nf++] = sim_activate_time (u);
            sim_cancel (u);
        }
    }
}

static void unfreeze (void)
{
    int i;

    slp.frozen += sim_gtime () - slp.sstart;
    for (i = 0; i < slp.nf; i++)
        sim_activate (slp.fu[i], slp.ft[i] > 1 ? slp.ft[i] - 1 : 1);
    slp.nf = 0;
}

static uint16 active_sources (void)
{
    uint16 a = 0;
    int i;

    if (bac.level[M63_LINE_NMI])
        a |= WK_NMI;
    if (bac.level[M63_LINE_IRQ])
        a |= WK_IRQ;
    if (bac.level[M63_LINE_FIRQ])
        a |= WK_FIRQ;
    for (i = 0; i < 8; i++)
        if (bac.level[M63_LINE_EIRQ + i])
            a |= (uint16) WK_EXT (i);
    if (slp.cause & WK_TIMER)
        a |= WK_TIMER;
    return a;
}

static int any_line (void)
{
    int i;

    for (i = 0; i < NLINES; i++)
        if (bac.level[i])
            return 1;
    return 0;
}

/* EIRQ14 while a bit of WAKE_CAUSE is set: the wake-up always ends SYNC / CWAI, even when its source is an event that leaves no
   interrupt of its own (the character lost by ACIA0) or a pin that is already released */
static void cause_line (void)
{
    m63f09_irq (SLEEP_LINE, slp.cause != 0);
}

static void wake_up (void)
{
    if (slp.smode >= 2)
        unfreeze ();
    slp.state = 0;
    slp.status = (uint8) (0x80 | slp.smode);
    slp.mode = 0;
}

static void start_wake (uint16 src)
{
    slp.cause |= src;
    if (slp.smode == 3) {
        double c = (double) slp.relock_us * (double) m63f09_cpu_hz / 1.0e6;

        slp.state = 2;
        sim_activate (&bac_units[1], c < 1.0 ? 1 : (int32) (c + 0.5));
    } else
        wake_up ();
    cause_line ();
}

/* A line has been asserted: does it end the sleep */
void m63f09_sleep_check (void)
{
    uint16 src;

    if (slp.state != 1)
        return;
    src = (uint16) (active_sources () & slp.mask);
    if (src || (slp.smode == 1 && any_line ()))
        start_wake (src);
}

/* An event that is a wake source by itself (start bit on ACIA0 / ACIA1, PS/2 clock): 1 when the SoC is frozen (the event is lost) */
int m63f09_sleep_event (uint16 src)
{
    if (slp.state == 0 || slp.smode < 2)
        return 0;
    if (slp.state == 1 && (slp.mask & src))
        start_wake (src);
    return 1;
}

int m63f09_sleeping (void)
{
    return slp.state != 0;
}

/* sim_instr: no started core can run.  Enters the sleep when it is asked and possible ; 1 while the SoC sleeps. */
int m63f09_sleep_idle (void)
{
    int k;

    if (slp.state)
        return 1;
    if (!(slp.mode & 3))
        return 0;
    for (k = 0; k < m63f09_ncores; k++)
        if (m63f09_bac_started (k) && (!m63f09_cores[k].wait || m63f09_wake_pending (&m63f09_cores[k])))
            return 0;
    if (sim_is_active (&dma_unit))
        return 0;
    for (k = 0; k < m63f09_ncores; k++)
        if (sim_is_active (&mmu_unit[k]))
            return 0;
    if (any_line () || (bac.ipi & bac.config))          /* as the RTL: no sleep while an interrupt line is active */
        return 0;
    slp.smode = slp.mode & 3;
    slp.state = 1;
    slp.sstart = sim_gtime ();
    slp.sleeps++;
    if (slp.smode >= 2)
        freeze ();
    return 1;
}

static t_stat timer_svc (UNIT *uptr)
{
    if (!slp.trun)
        return SCPE_OK;
    if (timer_left () != 0) {                           /* a long time split into several events */
        timer_schedule ();
        return SCPE_OK;
    }
    slp.trun = 0;
    slp.cause |= WK_TIMER;
    cause_line ();
    m63f09_sleep_check ();
    return SCPE_OK;
}

static t_stat relock_svc (UNIT *uptr)
{
    if (slp.state == 2)
        wake_up ();
    return SCPE_OK;
}

static uint8 sleep_rd (uint32 off)
{
    switch (off) {
    case 32: return slp.mode;
    case 33: { uint8 v = slp.status; slp.status &= 0x7F; return v; }
    case 34: return (uint8) (slp.mask >> 8);
    case 35: return (uint8) slp.mask;
    case 36: return (uint8) (slp.cause >> 8);
    case 37: return (uint8) slp.cause;
    case 40: case 41: case 42: case 43: return (uint8) (timer_left () >> (8 * (43 - off)));
    default: return 0;
    }
}

static void sleep_wr (uint32 off, uint8 val)
{
    switch (off) {
    case 32: slp.mode = (uint8) (val & 0x07); break;
    case 34: slp.mask = (uint16) ((val << 8) | (slp.mask & 0xFF)); break;
    case 35: slp.mask = (uint16) ((slp.mask & 0xFF00) | val); break;
    case 36: slp.cause &= (uint16) ~(val << 8); cause_line (); break;
    case 37: slp.cause &= (uint16) ~val; cause_line (); break;
    case 40: case 41: case 42: slp.tstage[off - 40] = val; break;
    case 43:
        slp.timer = ((uint32) slp.tstage[0] << 24) | ((uint32) slp.tstage[1] << 16) | ((uint32) slp.tstage[2] << 8) | val;
        slp.trun = slp.timer != 0;
        slp.tdiv = (slp.mask & WK_TDIV) != 0;
        slp.tstart = sim_gtime ();
        timer_schedule ();
        break;
    default: break;
    }
}

/* FPU_BY_CORE of SoC.vhd : one FPU per core (the SoC as built) or one shared FPU (default of the RTL emulator).  Only the
   information register tells the software : the FPU itself is modelled the same way in both cases. */
static int32 bac_shared_fpu = 0;

static t_stat bac_show_fpu (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "FPU=%s\n", bac_shared_fpu ? "SHARED" : "DEDICATED");
    return SCPE_OK;
}

static t_stat bac_set_fpu (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    if (cptr && !strcmp (cptr, "SHARED"))
        bac_shared_fpu = 1;
    else if (cptr && !strcmp (cptr, "DEDICATED"))
        bac_shared_fpu = 0;
    else
        return SCPE_ARG;
    return SCPE_OK;
}

static int bac_rd (void *ctx, uint32 off, uint8 *val)
{
    off &= 0x3F;
    if (off == 38) {
        *val = bac.ipi;
        return 0;
    }
    if (off >= 32) {
        *val = sleep_rd (off);
        return 0;
    }
    if (off == 0)
        *val = bac.config;
    else if (off == 1)
        *val = (uint8) (1u << m63f09_cur);
    else if (off >= 2 && off <= 28)
        *val = bac.mask[off - 2];
    else if (off == 29)
        /* as 63F81.vhd : the register exists only in a SoC of several cores */
        *val = (m63f09_ncores == 1) ? 0 : (uint8) ((m63f09_ncores << 4) | (bac_shared_fpu ? 0x08 : 0) | m63f09_cur);
    else if (off == 30)
        *val = bac.speed;
    else
        *val = (uint8) ((300 + bac.speed / 2) / bac.speed);
    return 0;
}

static int bac_wr (void *ctx, uint32 off, uint8 val)
{
    off &= 0x3F;
    if (off == 38) {
        ipi_wr (val);
        return 0;
    }
    if (off >= 32) {
        sleep_wr (off, val);
        return 0;
    }
    if (off == 0) {
        uint8 own = (uint8) (1u << m63f09_cur), v = (uint8) (val & cpu_mask ());
        uint8 old = bac.config;
        int k;

        if (v) {
            bac.config = (uint8) ((v & ~own) | (bac.config & own));
            for (k = 0; k < m63f09_ncores; k++)         /* a core that starts again: its time is the time of the writer */
                if (!((old >> k) & 1) && ((bac.config >> k) & 1))
                    m63f09_cores[k].now = m63f09_cores[m63f09_cur].now;
            route_all ();
        }
    } else if (off >= 2 && off <= 28) {
        bac.mask[off - 2] = val;
        route_all ();
    }
    else if (off == 30 && val >= 3 && val <= 128) {
        bac.speed = val;
        m63f09_bac_apply_speed ();
    }
    return 0;
}

static t_stat bac_reset (DEVICE *dptr)
{
    int i;

    bac.config = 1;
    memset (bac.mask, 0xFF, sizeof (bac.mask));
    bac.speed = 3;
    m63f09_bac_apply_speed ();
    memset (bac.last, 0, sizeof (bac.last));
    for (i = 0; i < NLINES; i++)
        if (bac.level[i])                               /* the devices keep their lines: the routing starts again from core 0 */
            m63f09_set_line (&m63f09_cores[bac.target[i]], i, 0), bac.level[i] = 0;
    bac.ipi = 0;
    for (i = 0; i < m63f09_ncores; i++)
        m63f09_set_line (&m63f09_cores[i], SLEEP_LINE, 0);
    memset (bac.target, 0, sizeof (bac.target));
    memset (bac.sel, 0, sizeof (bac.sel));
    bac.lock = -1;
    slp.mode = slp.status = 0;                          /* SLEEP: RESET_n is always a wake source */
    slp.mask = WK_VALID;
    slp.cause = 0;
    slp.trun = 0;
    slp.tdiv = 0;
    slp.state = 0;
    slp.nf = 0;
    slp.frozen = 0;
    sim_cancel (&bac_units[0]);
    sim_cancel (&bac_units[1]);
    m63f09_io_register (BAC_BASE, 0x1000, bac_rd, bac_wr, NULL, &bac_dev);
    return SCPE_OK;
}

UNIT bac_units[2] = { { UDATA (&timer_svc, 0, 0) }, { UDATA (&relock_svc, 0, 0) } };

static int line_of_name (CONST char *cptr)
{
    char *end;
    long n;

    if (!cptr)
        return -1;
    if (!strcmp (cptr, "NMI"))
        return M63_LINE_NMI;
    if (!strcmp (cptr, "IRQ"))
        return M63_LINE_IRQ;
    if (!strcmp (cptr, "FIRQ"))
        return M63_LINE_FIRQ;
    if (strncmp (cptr, "EIRQ", 4))
        return -1;
    n = strtol (cptr + 4, &end, 10);
    if (end == cptr + 4 || *end || n < 0 || n > 23)
        return -1;
    return M63_LINE_EIRQ + (int) n;
}

static t_stat bac_set_pin_any (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    int line = line_of_name (cptr);

    if (line < 0)
        return SCPE_ARG;
    m63f09_irq (line, val);
    return SCPE_OK;
}

static t_stat bac_set_pin (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r = bac_set_pin_any (uptr, val, cptr, desc);

    m63f09_view_sync ();                                /* IRQLINES of the core shown */
    return r;
}

static t_stat bac_set_relock (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value n;

    if (!cptr)
        return SCPE_ARG;
    n = get_uint (cptr, 10, 100000, &r);
    if (r != SCPE_OK)
        return r;
    slp.relock_us = (int) n;
    return SCPE_OK;
}

static t_stat bac_show_sleep (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    static const char *const st_name[3] = { "awake", "asleep", "relock of the generator" };

    fprintf (st, "SLEEP_MODE %d, %s (mode %d), %u sleeps, relock %d us, wake timer %u", slp.mode & 3, st_name[slp.state], slp.smode,
             slp.sleeps, slp.relock_us, timer_left ());
    fputc ('\n', st);
    return SCPE_OK;
}

MTAB bac_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, NULL, "ASSERT", &bac_set_pin, NULL, NULL, "ASSERT=NMI|IRQ|FIRQ|EIRQn: drive a line" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, NULL, "RELEASE", &bac_set_pin, NULL, NULL, "RELEASE=NMI|IRQ|FIRQ|EIRQn: release a line" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "SLEEP", "RELOCK", &bac_set_relock, &bac_show_sleep, NULL,
      "RELOCK=us: relock time of the generator after a sleep of mode 3" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "FPU", "FPU", &bac_set_fpu, &bac_show_fpu, NULL,
      "FPU=DEDICATED|SHARED: one FPU per core (default) or one for all" },
    { 0 }
};

REG bac_reg[] = {
    { HRDATAD (CONFIG, bac.config, 8, "configuration: bit n = core n started") },
    { BRDATAD (MASKS, bac.mask, 16, 8, NLINES, "assignment masks: NMI, IRQ, FIRQ, EIRQ0..23") },
    { BRDATAD (LAST, bac.last, 10, 8, NLINES, "last core interrupted, by line (FIRQ, IRQ, EIRQ0..23, NMI)") },
    { BRDATAD (ROUTED, bac.sel, 2, 1, NLINES, "line routed to a core, by line") },
    { BRDATAD (TARGET, bac.target, 10, 8, NLINES, "core of the routed line, by line") },
    { DRDATAD (SPEED, bac.speed, 8, "divider N of the tick clock (cores at 300 / N MHz)") },
    { DRDATAD (LOCK, bac.lock, 8, "core that holds LOCK (-1 none)"), REG_HRO },
    { HRDATAD (IPI, bac.ipi, 8, "requests between cores (+38), bit n = core n"), REG_RO },
    { HRDATAD (SLEEPMODE, slp.mode, 8, "SLEEP_MODE") },
    { HRDATAD (WAKEMASK, slp.mask, 16, "WAKE_MASK") },
    { HRDATAD (WAKECAUSE, slp.cause, 16, "WAKE_CAUSE") },
    { DRDATAD (SLEEPSTATE, slp.state, 8, "0 awake, 1 asleep, 2 relock"), REG_RO },
    { DRDATAD (SLEEPS, slp.sleeps, 32, "sleeps entered"), REG_RO },
    { NULL }
};

DEVICE bac_dev = {
    "BAC", bac_units, bac_reg, bac_mod,
    2, 16, 8, 1, 16, 8,
    NULL, NULL, &bac_reset, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
