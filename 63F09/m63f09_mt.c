/* m63f09_mt.c: one host thread per simulated core (SET CPU THREADS)

   Copyright (C) 2026 Dr. BERTRAND Joel, Claude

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

   Design : 63F09/THREADS.md.  In short :
     - a core runs its instructions without any lock (its registers and its MMU are its own ; memory is read and written
       with atomic byte accesses) ;
     - everything else is done under the monitor m.  Its holder owns SIMH (event queue, time, devices) ;
     - "the world is stopped" (excl_begin) : every other core is between two instructions, or blocked waiting for the
       exclusivity itself.  Events, writes to the companion, to the AMC, to the configuration of the BAC, to the MMU of
       another core and LOCK run like this ;
     - interrupt lines go to a mailbox of the core, which copies it between two instructions (attn).
   Every variable of this file is read and written under m, except the few declared atomic.
*/

#include <pthread.h>
#include <signal.h>
#include <string.h>
#include <time.h>
#include "m63f09_defs.h"

#define QMAX        2000                                /* cycles a core runs between two synchronisations */
#define QMIN        400                                 /* near events : no lock every few instructions */
#define CAP         (4 * QMAX)                          /* lead a core may keep over the time of the system */
#define SPINS       2000                                /* turns of active wait before sleeping */

enum { ST_RUN, ST_IDLE, ST_BLOCKED, ST_EXIT };

typedef struct {
    int attn __attribute__ ((aligned (64)));            /* atomic : look at the monitor before the next instruction */
    int state;
    int spin;                                           /* the last instruction was bra * */
    int dirty;                                          /* the mailbox has changed since it was read */
    int buslock;                                        /* the exclusivity held for LOCK */
    int seen_reset;
    uint32 lines, edges;                                /* mailbox of m63f09_set_line */
    int nmi;
    t_uint64 pub, base;                                 /* cycles of the core : published, already counted in the time */
    t_uint64 icount;
    pthread_cond_t cv;                                  /* the core waits here while it is idle */
    pthread_t th;
} mtc_t;

int m63f09_mt_active = 0;                               /* written only while there is one thread */
__thread int m63f09_mt_held = 0;                        /* this thread holds the monitor */

static pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv_excl, cv_quiet;
static mtc_t mt[M63_MAXCORES];
static int running;                                     /* threads in ST_RUN */
static int excl = -1, depth;                            /* the thread that has stopped the world */
static int stopping;                                    /* atomic */
static int reset_count;                                 /* atomic : resets of the SoC during the run */
static int stop_core, stop_why, clock_busy;
static t_stat stop_reason;
static t_uint64 *now_sys;                               /* time of the system (m63f09_cpu.c) */
static t_uint64 owed;                                   /* cycles of idle time not yet slept */
static m63f09_core_t reset_image[M63_MAXCORES];         /* the cores just after a reset */

#ifdef SIM_ASYNCH_IO
extern pthread_t sim_asynch_main_threadid;
static pthread_t main_id;
#define OWN_SIMH()      (sim_asynch_main_threadid = pthread_self ())
#define DISOWN_SIMH()   (sim_asynch_main_threadid = main_id)
#else
#define OWN_SIMH()
#define DISOWN_SIMH()
#endif

static inline void cpu_pause (void)
{
#if defined (__x86_64__) || defined (__i386__)
    __builtin_ia32_pause ();
#endif
}

static void mt_lock (void)
{
    int i;

    for (i = 0; i < SPINS / 4; i++) {
        if (pthread_mutex_trylock (&m) == 0)
            goto held;
        cpu_pause ();
    }
    pthread_mutex_lock (&m);
held:
    m63f09_mt_held = 1;
    OWN_SIMH ();
}

static void mt_unlock (void)
{
    DISOWN_SIMH ();
    m63f09_mt_held = 0;
    pthread_mutex_unlock (&m);
}

static void mt_wait (pthread_cond_t *cv)
{
    pthread_cond_wait (cv, &m);
    OWN_SIMH ();
}

/* Waits on cv for us microseconds at most */
static void mt_timedwait (pthread_cond_t *cv, long us)
{
    struct timespec t;

    clock_gettime (CLOCK_MONOTONIC, &t);
    t.tv_nsec += us * 1000L;
    while (t.tv_nsec >= 1000000000L) {
        t.tv_nsec -= 1000000000L;
        t.tv_sec++;
    }
    pthread_cond_timedwait (cv, &m, &t);
    OWN_SIMH ();
}

static int attn_get (int k)
{
    return __atomic_load_n (&mt[k].attn, __ATOMIC_ACQUIRE);
}

static void attn_set (int k, int v)
{
    __atomic_store_n (&mt[k].attn, v, __ATOMIC_RELEASE);
}

static int is_stopping (void)
{
    return __atomic_load_n (&stopping, __ATOMIC_ACQUIRE);
}

/* Core k has something to see : wakes it if it sleeps */
static void kick (int k)
{
    attn_set (k, 1);
    pthread_cond_signal (&mt[k].cv);
}

static void kick_all (void)
{
    int k;

    for (k = 0; k < m63f09_ncores; k++)
        kick (k);
}

static void set_stop (t_stat reason, int k)
{
    if (is_stopping () && !(stop_reason == STOP_LOOP && reason != STOP_LOOP))
        return;
    stop_reason = reason;
    stop_core = k;
    stop_why = m63f09_why;
    __atomic_store_n (&stopping, 1, __ATOMIC_RELEASE);
    kick_all ();
    pthread_cond_broadcast (&cv_excl);
    pthread_cond_broadcast (&cv_quiet);
}

/* A thread leaves ST_RUN */
static void leave_run (int k, int state)
{
    mt[k].state = state;
    __atomic_store_n (&running, running - 1, __ATOMIC_RELEASE);
    if (running <= 1)
        pthread_cond_broadcast (&cv_quiet);
    if (running == 0 && excl >= 0 && excl != k)
        pthread_cond_signal (&mt[excl].cv);             /* the holder of LOCK is idle : it runs the clock */
}

static void enter_run (int k)
{
    mt[k].state = ST_RUN;
    __atomic_store_n (&running, running + 1, __ATOMIC_RELEASE);
}

/* Waits until the thread that has stopped the world lets it go (m held on entry and on return) */
static void wait_excl (void)
{
    int i;

    mt_unlock ();
    for (i = 0; i < SPINS && __atomic_load_n (&excl, __ATOMIC_ACQUIRE) >= 0; i++)
        cpu_pause ();
    mt_lock ();
    if (excl >= 0)
        mt_wait (&cv_excl);
}

/* Stops the world.  The caller holds m and is in ST_RUN. */
static void excl_begin (int k)
{
    int j, i;

    while (excl >= 0 && excl != k) {
        leave_run (k, ST_BLOCKED);
        wait_excl ();
        enter_run (k);
    }
    __atomic_store_n (&excl, k, __ATOMIC_RELEASE);
    depth++;
    for (j = 0; j < m63f09_ncores; j++)
        if (j != k && mt[j].state == ST_RUN)
            attn_set (j, 1);
    if (running > 1) {                                  /* they are between two instructions most often : active wait */
        mt_unlock ();
        for (i = 0; i < SPINS * 4 && __atomic_load_n (&running, __ATOMIC_ACQUIRE) > 1; i++)
            cpu_pause ();
        mt_lock ();
        while (running > 1)
            mt_wait (&cv_quiet);
    }
}

static void excl_end (void)
{
    if (--depth > 0)
        return;
    __atomic_store_n (&excl, -1, __ATOMIC_RELEASE);
    pthread_cond_broadcast (&cv_excl);
}

/* Interrupt lines ------------------------------------------------------------------------------------------------------------- */

static void post_line (int k, int line, int level)
{
    uint32 bit = 1u << line;

    if (level && !(mt[k].lines & bit)) {
        if (line == M63_LINE_NMI)
            mt[k].nmi = 1;
        else if (line >= M63_LINE_EIRQ)
            mt[k].edges |= 1u << (line - M63_LINE_EIRQ);
    } else if ((level != 0) == ((mt[k].lines & bit) != 0))
        return;
    if (level)
        mt[k].lines |= bit;
    else
        mt[k].lines &= ~bit;
    mt[k].dirty = 1;
    kick (k);
}

void m63f09_mt_set_line (m63f09_core_t *c, int line, int level)
{
    int held = m63f09_mt_held;

    if (!held)
        mt_lock ();
    /* not c->id : the owner of the core may be writing the whole structure (restoration after a page fault) */
    post_line ((int) (c - m63f09_cores), line, level);
    if (!held)
        mt_unlock ();
}

/* The mailbox into the core, by its own thread, between two instructions */
static void import (int k)
{
    m63f09_core_t *c = &m63f09_cores[k];

    if (!mt[k].dirty)
        return;
    mt[k].dirty = 0;
    c->irq_lines = mt[k].lines;
    c->eirq_edge |= mt[k].edges;
    mt[k].edges = 0;
    if (mt[k].nmi)
        c->nmi_pend = 1;
    mt[k].nmi = 0;
    if (mt[k].spin && m63f09_wake_pending (c))          /* bra * that is going to be interrupted : no more a spin */
        mt[k].spin = c->spin = 0;
}

/* The reset of the SoC during a run (watchdog) : called by the reset of the CPU, the world is stopped */
void m63f09_mt_reset (void)
{
    int k;

    if (!m63f09_mt_active)
        return;
    for (k = 0; k < M63_MAXCORES; k++) {
        reset_image[k] = m63f09_cores[k];
        mt[k].lines = mt[k].edges = 0;
        mt[k].nmi = mt[k].dirty = mt[k].spin = 0;
    }
    __atomic_store_n (&reset_count, reset_count + 1, __ATOMIC_RELEASE);
    kick_all ();
}

/* Time ------------------------------------------------------------------------------------------------------------------------ */

/* The time of the system advances by the smallest advance of the cores that execute, never beyond the next event */
static void sync_time (int k)
{
    t_uint64 adv = 0;
    int j, any = 0;

    mt[k].pub = m63f09_cores[k].now;
    for (j = 0; j < m63f09_ncores; j++) {
        t_uint64 d;

        if (mt[j].state != ST_RUN)
            continue;
        d = mt[j].pub > mt[j].base ? mt[j].pub - mt[j].base : 0;
        if (!any || d < adv)
            adv = d;
        any = 1;
    }
    if (any && sim_interval > 0) {
        if (adv > (t_uint64) sim_interval)
            adv = (t_uint64) sim_interval;
        *now_sys += adv;
        sim_interval -= (int32) adv;
        for (j = 0; j < m63f09_ncores; j++)
            if (mt[j].state == ST_RUN)
                mt[j].base += adv;
    }
    if (mt[k].pub > mt[k].base + CAP)
        mt[k].base = mt[k].pub - CAP;
}

/* The events that are due, with the world stopped.  The caller holds m and is in ST_RUN. */
static void events (int k)
{
    excl_begin (k);
    if (!is_stopping () && (sim_interval <= 0 || stop_cpu)) {
        int32 debt = sim_interval < 0 ? -sim_interval : 0;
        int slept = m63f09_sleeping ();
        t_stat r;

        sim_interval = 0;
        r = sim_process_event ();
        sim_interval -= debt;
        if (r != SCPE_OK)
            set_stop (r, k);
        if (slept != m63f09_sleeping ())
            kick_all ();
    }
    excl_end ();
}

/* Idle cores ------------------------------------------------------------------------------------------------------------------ */

static int can_run (int k)
{
    m63f09_core_t *c = &m63f09_cores[k];

    if (!m63f09_bac_started (k) || m63f09_sleeping ())
        return 0;
    return !(c->wait && !m63f09_wake_pending (c));
}

/* Every core that can run spins on bra * (as sim_instr) : the run stops */
static void check_loop (void)
{
    int j, spinner = -1;

    for (j = 0; j < m63f09_ncores; j++) {
        if (excl >= 0 && mt[excl].buslock && j != excl)
            continue;                                   /* LOCK : only its holder counts */
        if (mt[j].state == ST_IDLE) {
            if (attn_get (j))
                return;                                 /* it has something to see first */
            continue;
        }
        if (!mt[j].spin || mt[j].dirty)
            return;
        spinner = j;
    }
    if (spinner >= 0)
        set_stop (STOP_LOOP, spinner);
}

/* No core executes : core k (idle) lets the time go to the next event, at the pace of the real time */
static void clock_step (int k)
{
    int cycles, j;
    t_uint64 ms = m63f09_cpu_hz / 1000;

    for (j = 0; j < m63f09_ncores; j++)
        if (mt[j].state == ST_IDLE && attn_get (j)) {   /* a core is waking up */
            mt_timedwait (&mt[k].cv, 20);
            return;
        }
    clock_busy = 1;
    m63f09_sleep_idle ();                               /* the SoC may enter SLEEP */
    if (sim_clock_queue == QUEUE_LIST_END) {
        set_stop (STOP_WAIT, k);
        clock_busy = 0;
        return;
    }
    cycles = sim_interval > 0 ? sim_interval : 0;
    if (ms != 0 && (t_uint64) cycles > ms)
        cycles = (int) ms;
    if (ms != 0) {
        owed += (t_uint64) cycles;
        while (owed >= ms && running == 0 && !attn_get (k) && !is_stopping ()) {
            mt_timedwait (&mt[k].cv, 1000);
            owed -= ms;
        }
    }
    if (running == 0 && !attn_get (k) && !is_stopping ()) {
        if (cycles > sim_interval)
            cycles = sim_interval > 0 ? sim_interval : 0;
        *now_sys += (t_uint64) cycles;
        sim_interval -= cycles;
        if (sim_interval <= 0 || stop_cpu) {
            enter_run (k);
            events (k);
            leave_run (k, ST_IDLE);
        }
    }
    clock_busy = 0;
}

/* A reset has released LOCK : core k lets go of the exclusivity it held for it */
static void check_buslock (int k)
{
    if (mt[k].buslock && m63f09_bac_lock_owner () != k) {
        mt[k].buslock = 0;
        excl_end ();
    }
}

/* Core k cannot run : waits until it can (or the run stops).  The caller holds m and is in ST_RUN ; so on return. */
static void park (int k)
{
    m63f09_core_t *c = &m63f09_cores[k];
    int i;

    mt[k].spin = c->spin = 0;
    leave_run (k, ST_IDLE);
    while (!is_stopping ()) {
        attn_set (k, 0);
        import (k);
        check_buslock (k);                              /* the watchdog may fire while the holder of LOCK is idle */
        if (can_run (k)) {
            if (excl < 0 || excl == k)
                break;
            attn_set (k, 1);                            /* it is not idle : no STOP_LOOP, no clock meanwhile */
            wait_excl ();                               /* the end of the exclusivity signals cv_excl, not cv */
            continue;
        }
        check_loop ();
        if (is_stopping ())
            break;
        if (running == 0 && (excl < 0 || excl == k) && !clock_busy) {
            clock_step (k);
            continue;
        }
        mt_unlock ();                                   /* a short active wait : a request between cores comes fast */
        for (i = 0; i < SPINS && !attn_get (k); i++)
            cpu_pause ();
        mt_lock ();
        if (!attn_get (k) && !is_stopping ()) {
            if (running == 0 && (excl < 0 || excl == k) && !clock_busy)
                continue;
            mt_wait (&mt[k].cv);
        }
    }
    enter_run (k);
    if (c->now < *now_sys)
        c->now = *now_sys;
    mt[k].pub = mt[k].base = c->now;
}

/* Between two instructions of core k : everything it has to do under the monitor.  Returns the cycle count up to which
   it may go on without coming back, or 0 to leave the run. */
static t_uint64 boundary (int k)
{
    m63f09_core_t *c = &m63f09_cores[k];
    t_uint64 limit = 0;
    int32 q;

    mt_lock ();
    while (!is_stopping ()) {
        attn_set (k, 0);
        if (mt[k].seen_reset != reset_count) {
            mt[k].seen_reset = reset_count;
            c->now = mt[k].pub = mt[k].base = *now_sys;
        }
        import (k);
        check_buslock (k);
        if (excl >= 0 && excl != k) {
            leave_run (k, ST_BLOCKED);
            wait_excl ();
            enter_run (k);
            continue;
        }
        sync_time (k);
        if (sim_interval <= 0 || stop_cpu) {
            events (k);
            continue;
        }
        if (!can_run (k)) {
            park (k);
            continue;
        }
        if (mt[k].spin) {
            check_loop ();
            if (is_stopping ())
                break;
        }
        q = sim_interval > QMAX ? QMAX : sim_interval < QMIN ? QMIN : sim_interval;
        limit = c->now + (t_uint64) q;
        break;
    }
    mt_unlock ();
    return limit;
}

static void set_spin (int k, int v)
{
    mt_lock ();
    m63f09_cores[k].spin = (uint8) v;
    mt[k].spin = v;
    if (v)
        check_loop ();
    mt_unlock ();
}

/* The thread of core k */
static void core_loop (int k)
{
    m63f09_core_t *c = &m63f09_cores[k];
    t_uint64 limit = 0, n = 0;

    m63f09_cur = k;
    for (;;) {
        int r, cycles, gen;
        uint32 io0;

        if (__atomic_load_n (&mt[k].attn, __ATOMIC_ACQUIRE) || c->now >= limit || c->wait) {
            /* a waiting core whose interrupt is there goes on : boundary () comes back with it at once */
            limit = boundary (k);
            if (limit == 0)
                break;
        }
        io0 = m63f09_io_count;
        gen = __atomic_load_n (&reset_count, __ATOMIC_ACQUIRE);
        cycles = 1;
        r = m63f09_step (c, &cycles);
        if (gen != __atomic_load_n (&reset_count, __ATOMIC_ACQUIRE)) {
            mt_lock ();                                 /* the SoC was reset while this instruction waited */
            *c = reset_image[k];
            mt_unlock ();
            limit = 0;
            continue;
        }
        if (r == STOP_LOOP) {                           /* one core spins : the others go on */
            if (!c->spin)
                set_spin (k, 1);
            if (cycles < 1)
                cycles = 3;
        } else if (r != 0) {
            mt_lock ();
            set_stop (r, k);
            mt_unlock ();
            limit = 0;
            continue;
        } else if (c->spin)
            set_spin (k, 0);
        n++;
        c->now += (t_uint64) (cycles > 0 ? cycles : 1);
        if (m63f09_io_count != io0)                     /* a device may have scheduled an event */
            limit = c->now;
    }
    mt_lock ();
    if (mt[k].buslock) {                                /* LOCK stays in the BAC : taken again at the next run */
        mt[k].buslock = 0;
        excl_end ();
    }
    mt[k].icount = n;
    leave_run (k, ST_EXIT);
    mt_unlock ();
}

static void *core_thread (void *arg)
{
    core_loop ((int) ((mtc_t *) arg - mt));
    return NULL;
}

/* Accesses of a core to what is not memory -------------------------------------------------------------------------------------- */

#define IO_PLAIN    1
#define IO_EXCL     2
#define IO_CONFIG   3

/* Before an access to a device by a core (m63f09_read8 / m63f09_write8) ; the result is given to m63f09_mt_io_end */
int m63f09_mt_io_begin (t_addr pa, int wr)
{
    int k = m63f09_cur, how = IO_PLAIN;

    pa &= PA_MASK;
    mt_lock ();
    sync_time (k);                                      /* the device sees the time of now */
    if (wr && pa < PA_RAM_BASE)
        how = IO_EXCL;                                  /* the companion, the NOR : they may read the memory */
    else if (wr && (pa & ~(t_addr) 0xFFF) == 0xFFFFE1000ULL)
        how = IO_EXCL;                                  /* the AMC changes what an address is */
    else if (wr && (pa & ~(t_addr) 0xFFF) == 0xFFFFEA000ULL && ((pa & 0x3F) == 0 || (pa & 0x3F) == 30))
        how = IO_CONFIG;                                /* cores started or stopped, speed */
    else if (pa >= PA_MMU_BASE && pa < PA_MMU_BASE + M63_MAXCORES * 0x1000 && (int) ((pa - PA_MMU_BASE) >> 12) != k)
        how = IO_EXCL;                                  /* the MMU of another core */
    if (how != IO_PLAIN)
        excl_begin (k);
    return how;
}

void m63f09_mt_io_end (int how)
{
    if (how != IO_PLAIN)
        excl_end ();
    if (how == IO_CONFIG)
        kick_all ();
    mt_unlock ();
}

/* LOCK and UNLOCK (m63f09_bac.c) : begin, the BAC notes the owner, end */
void m63f09_mt_bus_begin (int k)
{
    mt_lock ();
    excl_begin (k);
}

void m63f09_mt_bus_end (int k, int held)
{
    if (held && !mt[k].buslock) {
        mt[k].buslock = 1;                              /* this exclusivity stays */
    } else {
        excl_end ();
        if (!held && mt[k].buslock) {
            mt[k].buslock = 0;
            excl_end ();
        }
    }
    mt_unlock ();
}

/* An operation of a core that needs the world stopped (CASB on a register) */
void m63f09_mt_excl (int on)
{
    if (on) {
        mt_lock ();
        excl_begin (m63f09_cur);
    } else {
        excl_end ();
        mt_unlock ();
    }
}

/* The run ---------------------------------------------------------------------------------------------------------------------- */

t_stat m63f09_mt_run (t_uint64 *sys_now, t_uint64 *icount)
{
    static int inited = 0;
    sigset_t block, old;
    t_uint64 last;
    int k, lk, created;

    if (!inited) {
        pthread_condattr_t a;

        pthread_condattr_init (&a);
        pthread_condattr_setclock (&a, CLOCK_MONOTONIC);
        pthread_cond_init (&cv_excl, &a);
        pthread_cond_init (&cv_quiet, &a);
        for (k = 0; k < M63_MAXCORES; k++)
            pthread_cond_init (&mt[k].cv, &a);
        pthread_condattr_destroy (&a);
        inited = 1;
    }
    m63f09_exec_init ();                                /* the decoding tables, before there is more than one thread */
    m63f09_comp_prepare ();                             /* the memories allocated at their first use */
    now_sys = sys_now;
    stopping = reset_count = clock_busy = 0;
    stop_reason = SCPE_OK;
    stop_core = 0;
    stop_why = 0;
    excl = -1;
    depth = 0;
    owed = 0;
    for (k = 0; k < M63_MAXCORES; k++) {
        m63f09_core_t *c = &m63f09_cores[k];

        c->spin = 0;
        if (c->now < *sys_now)
            c->now = *sys_now;
        mt[k].attn = 1;
        mt[k].state = k < m63f09_ncores ? ST_RUN : ST_EXIT;
        mt[k].spin = mt[k].dirty = mt[k].buslock = mt[k].seen_reset = mt[k].nmi = 0;
        mt[k].lines = c->irq_lines;
        mt[k].edges = 0;
        mt[k].pub = mt[k].base = c->now;
        mt[k].icount = 0;
    }
    running = m63f09_ncores;
    lk = m63f09_bac_lock_owner ();
    if (lk >= 0 && lk < m63f09_ncores && m63f09_bac_started (lk)) {
        excl = lk;
        depth = 1;
        mt[lk].buslock = 1;
    }
#ifdef SIM_ASYNCH_IO
    main_id = sim_asynch_main_threadid;
#endif
    m63f09_mt_active = 1;
    sigemptyset (&block);                               /* the signals stay with the thread of SIMH */
    sigaddset (&block, SIGINT);
    sigaddset (&block, SIGTERM);
    sigaddset (&block, SIGHUP);
    pthread_sigmask (SIG_BLOCK, &block, &old);
    for (created = 1; created < m63f09_ncores; created++)
        if (pthread_create (&mt[created].th, NULL, core_thread, &mt[created]) != 0) {
            mt_lock ();
            set_stop (SCPE_MEM, 0);
            running -= m63f09_ncores - created;
            for (k = created; k < m63f09_ncores; k++)
                mt[k].state = ST_EXIT;
            mt_unlock ();
            break;
        }
    pthread_sigmask (SIG_SETMASK, &old, NULL);
    core_loop (0);
    for (k = 1; k < created; k++)
        pthread_join (mt[k].th, NULL);
    m63f09_mt_active = 0;
    last = *sys_now;
    for (k = 0; k < m63f09_ncores; k++) {
        import (k);
        if (m63f09_cores[k].now > last)
            last = m63f09_cores[k].now;
        *icount += mt[k].icount;
    }
    for (k = 0; k < m63f09_ncores; k++)                 /* one time again for the interleaved scheduler */
        m63f09_cores[k].now = last;
    *sys_now = last;
    m63f09_cur = stop_core;
    m63f09_why = stop_why;
    return stop_reason;
}
