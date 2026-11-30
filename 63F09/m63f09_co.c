/* m63f09_co.c: one execution context per core, to interleave the cores between the bus accesses of an instruction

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

   With SET CPU INTERLEAVE=ACCESS or RANDOM, the instruction of a core runs in a context of its own (a coroutine : ucontext,
   its own stack) and gives the hand back to the scheduler of sim_instr before each byte it reads or writes on the bus
   (m63f09_co_yield, called by rd8k and wr8 of m63f09_exec.c).  The scheduler then chooses which core goes on : another core
   can thus read or write between two bytes of a 16- or 32-bit access, as on the SoC where only LOCK prevents it.  Only one
   context runs at a time : the order is decided by the scheduler, so a run is reproducible (same program, same mode, same
   seed : same interleaving).  The state that m63f09_exec.c keeps outside the context during an instruction (trap_pc,
   trap_cause, m63f09_stall, m63f09_why) is saved and restored around each yield by m63f09_exec.c itself.
*/

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdlib.h>
#include <ucontext.h>
#include "m63f09_defs.h"

#define CO_STACK    (256 * 1024)

typedef struct {
    ucontext_t ctx;
    char *stack;
    m63f09_core_t *c;
    int busy;                                           /* an instruction is in progress (suspended before an access) */
    int r, cycles;                                      /* result of the instruction, once it has ended */
    uint32 pos;                                         /* bus accesses made by the instruction so far */
} co_t;

static co_t co[M63_MAXCORES];
static ucontext_t sched;
static int co_cur = -1;                                 /* the context that runs, -1 : the scheduler */
int m63f09_co_drain = 0;                                /* the yields return at once (an instruction is finished as a whole) */
int m63f09_co_alone = 0;                                /* no other core can run now : the yields return at once */

static void co_main (void)
{
    for (;;) {
        co_t *k = &co[co_cur];

        k->cycles = 1;
        k->r = m63f09_step (k->c, &k->cycles);
        k->busy = 0;
        swapcontext (&k->ctx, &sched);
    }
}

/* Runs (or goes on with) the instruction of core id.  Returns 1 when the instruction has ended (*r, *cycles), 0 when it is
   suspended before a bus access. */
int m63f09_co_run (int id, m63f09_core_t *c, int *r, int *cycles)
{
    co_t *k = &co[id];

    if (k->stack == NULL) {
        k->stack = (char *) malloc (CO_STACK);
        if (k->stack == NULL) {                         /* no context : the instruction runs as a whole */
            *cycles = 1;
            *r = m63f09_step (c, cycles);
            return 1;
        }
        getcontext (&k->ctx);
        k->ctx.uc_stack.ss_sp = k->stack;
        k->ctx.uc_stack.ss_size = CO_STACK;
        k->ctx.uc_link = NULL;
        makecontext (&k->ctx, co_main, 0);
    }
    if (!k->busy) {
        k->busy = 1;
        k->c = c;
        k->pos = 0;
    }
    co_cur = id;
    swapcontext (&sched, &k->ctx);
    co_cur = -1;
    if (k->busy)
        return 0;
    *r = k->r;
    *cycles = k->cycles;
    return 1;
}

/* Called before each bus access of an instruction : gives the hand back to the scheduler */
void m63f09_co_yield (uint32 pos)
{
    co_t *k;

    if (co_cur < 0 || m63f09_co_drain || m63f09_co_alone)
        return;
    k = &co[co_cur];
    k->pos = pos;
    swapcontext (&k->ctx, &sched);
}

int m63f09_co_busy (int id)
{
    return co[id].busy;
}

uint32 m63f09_co_pos (int id)
{
    return co[id].pos;
}
