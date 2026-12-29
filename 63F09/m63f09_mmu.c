/* m63f09_mmu.c: MMU 63F29 of the 63F09 SoC (one per core)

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

   Functional model of ~/vhdl/63F09/63F09.srcs/sources_1/imports/rtl/63F29.vhd (the comments of the architecture are the specification).
   Four rings of 64 entries (tag = logical page bits 31-12, payload: 29 page of 4 MiB, 27 always mapped, 26 execute, 25 write, 24 read, 23-0 physical page),
   registers at $FFFD0000 + $1000 x core: +0 RING (bit 7 enables the MMU, bits 1-0 the ring wanted), +1 FUSE, +2 STATUS, +3 MAXRING,
   +4..+7 TAG_STAGING, +8 number of entries, $100.. the tags as a flat 5-bytes-per-2-entries stream, $600.. the ages (LRU), $800.. the payloads
   (the last byte of an entry commits it, in the entry the hardware chooses: the one holding the same tag, else a free one, else the oldest
   that is not always mapped).

   FUSE.  It counts bus cycles of the core, not instructions: the ring that translates the accesses (CURRENT_RING) follows RING(1:0)
   only while FUSE is 0, and the interrupt lines are masked while it is not.  The write of FUSE (ring 0 only) happens at the end of its cycle
   and wins over the decrement of that same cycle: with FUSE = k written in cycle Tw, FUSE is k at the start of cycle Tw + 1 and 0 at the start
   of cycle Tw + k + 1, and the ring changes for the accesses of that cycle and after.  The simulator counts the cycles of each instruction with
   the cycles of its table; the first byte fetched is the cycle 1 of the instruction, a data access is placed in the last cycle.  Exact at the
   boundary of an instruction (JMP, as in regress/asm/mmuU1.asm: 2+7+6 cycles after the write of FUSE) and for RTI (opcode in the old ring,
   the frame in the new one), approximate for a switch inside a long instruction.
   A vector fetch (SWI, TRAP, interrupt, page fault) enters ring 0 (RING(1:0) and CURRENT_RING forced to 0) and is looked up in ring 0 whatever
   the ring was.

   Register map: +12 INDIRECTIONS, PAYLOAD of ring r at $010 + 4r (MSB first, the last byte commits, ring = A(3:2)), the context engine at
   $020-$037.  The SoC is synthesised with LEGACY_WINDOWS = false (63F29.vhd, revision 1.34): no windows, every address that is not
   decoded reads $FF ; it is the default of the simulator.  SET MMU LEGACY adds the old windows of the tables $100-$FFF (a 63F29
   synthesised with LEGACY_WINDOWS = true), for programs written for them : they do NOT work on the SoC.
   Context engine (manual, chapter MMU, "Le moteur de contextes" ; 63F29.vhd ENGINE_REG, store CTX_STORE_63F8X of 63F81.vhd): a store of
   SET MMU SLOTS=n slots (256 in the SoC) shared by all the cores, one slot = the 64 entries of one ring of one task (payload, tag, age),
   tagged by a 16-bit task number whose bits 15-14 are the ring.  CTX_CMD: 0 NOP, 1 SAVE, 2 LOAD, 3 SWAP, 4 DROP, 5 CLEAR (the core is held
   during the command: m63f09_stall), 6 SPILL, 7 FILL (by the DMA, the core is not held: CTX_XSTATUS busy for about 8 us).  CTX_STATUS
   like the RTL: 7 ERR, 6 REFUSED, 5 FULL, 4 MISS, 3 HIT, 2 SRCH, 1 DONE, 0 BUSY.
   Not modelled: the micro-TLB (only a timing aid), the registers of the other cores seen through a halted core (the bus of a single core
   is simulated), the wait states of the register reads, the background search time (its result is immediate), the store being exclusive
   during a SPILL or FILL (the commands of the other cores are not delayed), ABORT of a command (they are instantaneous).
*/

#include <string.h>
#include "m63f09_defs.h"

#define NENT        64
#define PAY_LARGE (1u << 29)                            /* payload: a page of 4 MiB */
#define NRING       4
#define MMU_BASE    0xFFFFD0000ULL
#define MMU_STRIDE  0x1000ULL

typedef struct {
    uint8    ring, status, maxring;
    uint32   tag_stg, pay_stg;
    uint32   faddr;                                     /* FAULT_ADDR: virtual address of the last fault */
    int      ring_stg;
    uint32   bank[NRING][NENT];                         /* 20-bit tags */
    uint32   pay[NRING][NENT];
    uint8    lru[NRING][NENT];
    int      cur;                                       /* CURRENT_RING */
    t_uint64 cyc;                                       /* cycles of the core before the current instruction */
    uint32   tot;                                       /* cycles of the current instruction (0 until decoded) */
    t_uint64 sw;                                        /* first cycle with FUSE = 0 */
    int      pf_count, pf_entry;                        /* faults counted; 2, 1: handler's first instruction not over */
    /* context engine */
    uint8    cmd_last, ctx_st, task_curv, xstatus, xcause, xbusy, xwr;
    uint16   task_cur, task_next, slot_sel, xtask;
    int      xslot;
    t_uint64 xaddr;
} __attribute__ ((aligned (64))) mmu_t;                  /* a cache line of its own : one host thread per core */

static mmu_t mm[M63_MAXCORES];

#define MAXSLOTS    512
typedef struct {
    uint8  valid;
    uint16 tag;
    uint32 bank[NENT], pay[NENT];
    uint8  lru[NENT];
} slot_t;
static slot_t store[MAXSLOTS];
static int nslots = 256;                                /* SLOTS of CTX_STORE_63F8X in the SoC (BAC 63F81) */
static int legacy = 0;                                  /* LEGACY_WINDOWS (SET MMU NOLEGACY: false) */
static int reserved_slot[M63_MAXCORES];                 /* the slot of a FILL in progress, -1 */

extern DEVICE mmu_dev;
extern UNIT mmu_unit[M63_MAXCORES];

static mmu_t *M (const m63f09_core_t *c)
{
    return &mm[c->id];
}

static int fuse_val (const mmu_t *m, t_uint64 t)
{
    return m->sw > t ? (int) (m->sw - t > 255 ? 255 : m->sw - t) : 0;
}

/* CURRENT_RING follows RING(1:0) in every standard cycle with FUSE = 0 */
static void latch (mmu_t *m, t_uint64 t)
{
    if (m->sw <= t)
        m->cur = m->ring & 3;
}

static int is_free (uint32 p)
{
    return !(p & (1u << 27)) && !(p & (3u << 24));
}

int m63f09_mmu_active (const m63f09_core_t *c)
{
    const mmu_t *m = M (c);

    return m->ring != 0 || m->cur != 0 || m->sw > m->cyc;
}

/* USER of the VHDL (63F29.vhd) for the instruction that begins: MMU enabled and CURRENT_RING not 0 */
int m63f09_mmu_user (const m63f09_core_t *c)
{
    const mmu_t *m = M (c);

    return (m->ring & 0x80) && (m->sw <= m->cyc + 1 ? (m->ring & 3) : m->cur) != 0;
}

/* USER for what has just been read : the ring which translated the last access, where FUSE may have changed it in the
   middle of the instruction (RTI) */
int m63f09_mmu_user_data (const m63f09_core_t *c)
{
    const mmu_t *m = M (c);

    return (m->ring & 0x80) && m->cur != 0;
}

int m63f09_mmu_fuse_active (const m63f09_core_t *c)
{
    const mmu_t *m = M (c);

    return fuse_val (m, m->cyc + 1) != 0;
}

void m63f09_mmu_set_total (const m63f09_core_t *c, uint32 total)
{
    M (c)->tot = total;
}

void m63f09_mmu_advance (const m63f09_core_t *c, int cycles)
{
    mmu_t *m = M (c);

    m->cyc += (t_uint64) (cycles > 0 ? cycles : 0);
    m->tot = 0;
}

/* Page faults raised since the last handler which executed its first instruction (triple-fault detector of 63F09.vhd) */
int m63f09_mmu_pf_level (const m63f09_core_t *c)
{
    const mmu_t *m = M (c);

    return m->pf_count;
}

void m63f09_mmu_pf_begin (const m63f09_core_t *c)
{
    M (c)->pf_count++;
    M (c)->pf_entry = 0;
}

void m63f09_mmu_pf_done (const m63f09_core_t *c)
{
    M (c)->pf_entry = 2;                                /* the vector is loaded: the faults stay counted */
}

/* Called as an instruction starts: the count is cleared when the second one after a vector does */
void m63f09_mmu_pf_insn (const m63f09_core_t *c)
{
    mmu_t *m = M (c);

    if (m->pf_entry == 2)
        m->pf_entry = 1;
    else if (m->pf_entry == 1)
        m->pf_entry = m->pf_count = 0;
}

/* An entry and a 20-bit logical page.  Bit 29 of the payload: a page of 4 MiB, the bits 21-12 of the address are not compared and
   are those of the physical address (an entry of 4 KiB and one of 4 MiB over the same address: a double hit, as in the core). */
static int tag_match (uint32 bank, uint32 p, uint32 tag)
{
    return ((bank ^ tag) >> 10) == 0 && ((p & PAY_LARGE) != 0 || bank == tag);
}

static t_uint64 phys (uint32 p, uint32 la)
{
    uint32 ppn = p & 0xFFFFFF;

    if (p & PAY_LARGE)
        ppn = (ppn & 0xFFFC00) | ((la >> 12) & 0x3FF);
    return ((t_uint64) ppn << 12) | (la & 0xFFF);
}

/* Translation: returns 0 and the physical address, or 1 for a page fault (STATUS updated for a standard access).  kind: MMU_*.
   pos: the cycle of the instruction in which the access happens (1 = the first). */
int m63f09_mmu_xlate (const m63f09_core_t *c, uint32 la, int kind, uint32 pos, t_uint64 *pa)
{
    mmu_t *m = M (c);
    t_uint64 t = m->cyc + pos;
    int id = c->id, i, hits = 0, idx = -1, code;
    uint32 tag = la >> 12, p;

    if (kind == MMU_VECTOR) {
        if (!(m->ring & 0x80)) {
            *pa = PA_PREFIX | la;
            return 0;
        }
        m->ring &= (uint8) ~3;                          /* VEC_ENTRY: ring 0 */
        m->cur = 0;
        for (i = 0; i < NENT; i++)
            if (tag_match (m->bank[0][i], m->pay[0][i], tag)) {
                hits++;
                if (idx < 0)
                    idx = i;
            }
        if (hits != 1)
            return 1;                                   /* not mapped (or several entries): PAGEFAULT_n, STATUS untouched */
        p = m->pay[0][idx];
        *pa = (p & (1u << 24)) ? phys (p, la) : 0xFFFFFFFFFULL;   /* not readable: poison address */
        return 0;
    }
    latch (m, t);
    if (!(m->ring & 0x80) || (la & 0xFFFFF000u) == (uint32) (0xFFFD0000u + (uint32) id * 0x1000u)) {
        *pa = PA_PREFIX | la;                           /* MMU off, or the registers of its own MMU: not translated */
        return 0;
    }
    for (i = 0; i < NENT; i++)
        if (tag_match (m->bank[m->cur][i], m->pay[m->cur][i], tag) && (m->pay[m->cur][i] & (3u << 24))) {
            hits++;
            if (idx < 0)
                idx = i;
        }
    if (hits == 0)
        code = 1;
    else if (hits > 1) {
        m->status |= 0x80;
        code = 0;
    } else {
        p = m->pay[m->cur][idx];
        if (kind == MMU_FETCH_OP)
            code = ((p & (1u << 26)) && (p & (1u << 24))) ? -1 : 2;
        else if (kind == MMU_WRITE)
            code = (p & (1u << 25)) ? -1 : 4;
        else
            code = (p & (1u << 24)) ? -1 : 8;
        if (code < 0) {
            if (!(p & (1u << 27))) {                    /* ageing: the entry used goes to 0, the others of the ring age */
                int k;

                for (k = 0; k < NENT; k++)
                    if (k == idx)
                        m->lru[m->cur][k] = 0;
                    else if (m->lru[m->cur][k] != 0xFF)
                        m->lru[m->cur][k]++;
            }
            *pa = phys (p, la);
            return 0;
        }
    }
    m->status = (uint8) ((m->status & 0xC0) | (m->cur << 4) | code);
    m->faddr = la;                                      /* same event as STATUS */
    return 1;
}

/* Translation for the debugger (examine -v, the disassembly at a stop, the history) : no effect at all on the MMU (no latch of
   CURRENT_RING, no ageing, no STATUS, no FAULT_ADDR).  The entry may allow reading or executing.  0, or 1 when not mapped. */
int m63f09_mmu_peek (const m63f09_core_t *c, uint32 la, t_uint64 *pa)
{
    const mmu_t *m = M (c);
    int id = c->id, i, cur;
    uint32 tag = la >> 12, p;

    if (!(m->ring & 0x80) || (la & 0xFFFFF000u) == (uint32) (0xFFFD0000u + (uint32) id * 0x1000u)) {
        *pa = PA_PREFIX | la;
        return 0;
    }
    cur = m->sw <= m->cyc ? (m->ring & 3) : m->cur;
    for (i = 0; i < NENT; i++) {
        p = m->pay[cur][i];
        if (tag_match (m->bank[cur][i], p, tag) && (p & ((1u << 24) | (1u << 26)))) {
            *pa = phys (p, la);
            return 0;
        }
    }
    return 1;
}

/* Context engine and store ------------------------------------------------------------------------------------------------------- */

static int store_find (uint16 task)
{
    int i;

    for (i = 0; i < nslots; i++)
        if (store[i].valid && store[i].tag == task)
            return i;
    return -1;
}

static int store_free (void)
{
    int i, k;

    for (i = 0; i < nslots; i++) {
        if (store[i].valid)
            continue;
        for (k = 0; k < M63_MAXCORES; k++)
            if (reserved_slot[k] == i)
                break;
        if (k == M63_MAXCORES)
            return i;
    }
    return -1;
}

/* TASK_CUR of another core is this task (and was set by a write or a command that loads) */
static int current_elsewhere (const mmu_t *m, uint16 task)
{
    int k;

    for (k = 0; k < m63f09_ncores; k++)
        if (&mm[k] != m && mm[k].task_curv && mm[k].task_cur == task)
            return 1;
    return 0;
}

static void ctx_background (mmu_t *m)
{
    uint8 bg = store_find (m->task_next) >= 0 ? 0x08 : store_free () >= 0 ? 0x10 : 0x30;   /* HIT, MISS, MISS + FULL */

    m->ctx_st = (uint8) ((m->ctx_st & ~0x3C) | bg);
}

/* cycles of the core held by a command (simulation of the RTL, 100 MHz: a command with an immediate result 22-32 ns, SAVE / CLEAR 0.82 us,
   SWAP 1.47 us ; LOAD has the length of a SAVE) */
#define ENG_SHORT   3
#define ENG_ONE     82
#define ENG_TWO     147

static void ctx_command (mmu_t *m, int cmd)
{
    int rc = m->cur, rcc = m->task_cur >> 14, rcn = m->task_next >> 14, cs, ns, fr, i, refused, hit;
    int ok_cur = rcc >= rc, ok_next = rcn >= rc;
    uint8 fin = 0, pl = 0;

    m->cmd_last = (uint8) cmd;
    m->ctx_st &= 0x01;                                  /* a new command clears DONE, HIT, MISS, FULL, REFUSED, ERR, SRCH */
    if (cmd == 0) {
        m->ctx_st = 0;
        return;
    }
    if ((cmd == 1 && !ok_cur) || ((cmd == 2 || cmd == 4 || cmd == 5) && !ok_next) || (cmd == 3 && !(ok_cur && ok_next))) {
        m->ctx_st |= 0x40;                              /* REFUSED by rule 2, without DONE */
        m63f09_stall += ENG_SHORT;
        return;
    }
    if (cmd == 6 || cmd == 7) {                         /* SPILL / FILL: the plan of the store, then the DMA ; the core is not held */
        if (m->xbusy || !ok_next) {
            m->ctx_st |= 0x40;
            return;
        }
        ns = store_find (m->task_next);
        fr = store_free ();
        refused = cmd == 6 && current_elsewhere (m, m->task_next);
        if (cmd == 6) {
            if (refused) fin = 0x40; else if (ns < 0) fin = 0x10;
        } else {
            if (ns >= 0) fin = 0x40; else if (fr < 0) fin = 0x20;
        }
        m->xtask = m->task_next;
        m->xwr = (uint8) (cmd == 6);
        m->xslot = cmd == 6 ? ns : fr;
        m->xbusy = 1;
        m->xcause = 0;
        m->xstatus = 0x01;                              /* BUSY */
        /* the result of a refused plan comes at once, a transfer after the time of 64 words on the 64-bit bus (about 8 us) */
        if (fin) {
            m->xstatus = (uint8) (0x02 | (fin & 0x40 ? 0x10 : 0) | (fin & 0x20 ? 0x08 : 0) | (fin & 0x10 ? 0x04 : 0));
            m->xbusy = 0;
            return;
        }
        if (cmd == 7)
            reserved_slot[m - mm] = fr;
        sim_activate (&mmu_unit[m - mm], (int32) (8.0e-6 * (double) m63f09_cpu_hz));
        return;
    }
    cs = store_find (m->task_cur);
    ns = store_find (m->task_next);
    fr = store_free ();
    if (cs < 0)
        cs = fr;
    refused = (cmd == 2 || cmd == 3 || cmd == 5) && current_elsewhere (m, m->task_next);
    switch (cmd) {
        case 1: if (cs < 0) fin = 0x20; else pl = 0x01; break;
        case 2: if (refused) fin = 0x40; else if (ns < 0) fin = 0x10; else pl = 0x02 | 0x08; break;
        case 3: if (refused) fin = 0x40; else if (ns < 0) fin = 0x10; else if (cs < 0) fin = 0x20; else pl = 0x01 | 0x02 | 0x08; break;
        case 4: if (ns < 0) fin = 0x10; else pl = 0x04; break;
        case 5: if (refused) fin = 0x40; else pl = 0x20 | 0x08; break;
        default: fin = 0x80; break;
    }
    if (fin) {
        m->ctx_st = (uint8) ((fin & 0xF8) | 0x02);
        m63f09_stall += ENG_SHORT;
        return;
    }
    hit = (ns >= 0 && !(pl & 0x04)) || ((pl & 0x01) && m->task_next == m->task_cur);
    fin = hit ? 0x08 : 0x10;
    if (pl & 0x01) {                                    /* SAVE: the arrays of the ring of TASK_CUR go to its slot */
        slot_t *sl = &store[cs];

        for (i = 0; i < NENT; i++) {
            sl->bank[i] = m->bank[rcc][i];
            sl->pay[i] = m->pay[rcc][i];
            sl->lru[i] = m->lru[rcc][i];
        }
        sl->valid = 1;
        sl->tag = m->task_cur;
    }
    if (pl & 0x02) {                                    /* LOAD: the slot of TASK_NEXT replaces the arrays of its ring */
        const slot_t *sl = &store[ns];

        for (i = 0; i < NENT; i++) {
            m->bank[rcn][i] = sl->bank[i];
            m->pay[rcn][i] = sl->pay[i];
            m->lru[rcn][i] = sl->lru[i];
        }
    }
    if (pl & 0x20)                                      /* CLEAR */
        for (i = 0; i < NENT; i++) {
            m->bank[rcn][i] = 0;
            m->pay[rcn][i] = 0;
            m->lru[rcn][i] = 0;
        }
    if (pl & 0x04)                                      /* DROP */
        store[ns].valid = 0;
    if (pl & 0x08) {
        m->task_cur = m->task_next;
        m->task_curv = 1;
    }
    m->ctx_st = (uint8) ((fin & 0xF8) | 0x02);
    m63f09_stall += (pl & 0x01) && (pl & 0x02) ? ENG_TWO : (pl & 0x04) ? ENG_SHORT : ENG_ONE;
}

/* end of a SPILL / FILL: the DMA copies the slot (big-endian image, one 64-bit word per entry: payload, tag, age, 0000) */
static t_stat ctx_xfer_done (UNIT *uptr)
{
    int k = (int) (uptr - mmu_unit), i, j, cause;
    mmu_t *m = &mm[k];
    slot_t *sl;
    uint8 img[8 * NENT];

    if (!m->xbusy)
        return SCPE_OK;
    reserved_slot[k] = -1;
    sl = &store[m->xslot];
    if (m->xwr)
        for (i = 0; i < NENT; i++) {
            t_uint64 w = ((t_uint64) sl->pay[i] << 32) | ((t_uint64) (sl->bank[i] & 0xFFFFF) << 12) | ((t_uint64) sl->lru[i] << 4);

            for (j = 0; j < 8; j++)
                img[8 * i + j] = (uint8) (w >> (56 - 8 * j));
        }
    cause = m63f09_dma_ctx (m->xwr, m->xaddr, img, 8 * NENT);
    if (cause) {
        m->xstatus = 0x22;                              /* DONE, ERROR */
        m->xcause = (uint8) cause;
    } else {
        if (m->xwr)
            sl->valid = 0;                              /* SPILL: the slot is free */
        else {
            for (i = 0; i < NENT; i++) {
                t_uint64 w = 0;

                for (j = 0; j < 8; j++)
                    w = (w << 8) | img[8 * i + j];
                sl->pay[i] = (uint32) (w >> 32);
                sl->bank[i] = (uint32) (w >> 12) & 0xFFFFF;
                sl->lru[i] = (uint8) (w >> 4);
            }
            sl->valid = 1;                              /* FILL: valid only at the end */
            sl->tag = m->xtask;
        }
        m->xstatus = 0x02;
    }
    m->xbusy = 0;
    return SCPE_OK;
}

static void engine_rd (const mmu_t *m, uint32 off, uint8 *val)
{
    uint16 ss = m->slot_sel;

    switch (off) {
        case 0x20: *val = m->cmd_last; break;
        case 0x21: *val = m->ctx_st; break;
        case 0x27: *val = (uint8) (ss >> 8); break;
        case 0x28: *val = (uint8) ss; break;
        case 0x29: *val = ss < nslots ? (uint8) (store[ss].tag >> 8) : 0; break;
        case 0x2A: *val = ss < nslots ? (uint8) store[ss].tag : 0; break;
        case 0x2B: *val = ss < nslots ? store[ss].valid : 0; break;
        case 0x2D: *val = (uint8) (m->task_cur >> 8); break;
        case 0x2E: *val = (uint8) m->task_cur; break;
        case 0x2F: *val = (uint8) (m->task_next >> 8); break;
        case 0x30: *val = (uint8) m->task_next; break;
        case 0x31: *val = (uint8) ((m->xaddr >> 32) & 0xF); break;
        case 0x32: case 0x33: case 0x34: case 0x35: *val = (uint8) (m->xaddr >> (8 * (0x35 - off))); break;
        case 0x36: *val = m->xstatus; break;
        case 0x37: *val = m->xcause; break;
        default: *val = 0xFF; break;
    }
}

static void engine_wr (mmu_t *m, uint32 off, uint8 val)
{
    switch (off) {
        case 0x20: ctx_command (m, val & 0xF); break;
        case 0x27: m->slot_sel = (uint16) ((m->slot_sel & 0x00FF) | (val << 8)); break;
        case 0x28: m->slot_sel = (uint16) ((m->slot_sel & 0xFF00) | val); break;
        case 0x2D: m->task_cur = (uint16) ((m->task_cur & 0x00FF) | (val << 8)); break;
        case 0x2E: m->task_cur = (uint16) ((m->task_cur & 0xFF00) | val); m->task_curv = 1; break;
        case 0x2F: m->task_next = (uint16) ((m->task_next & 0x00FF) | (val << 8)); break;
        case 0x30: m->task_next = (uint16) ((m->task_next & 0xFF00) | val); ctx_background (m); break;
        case 0x31: case 0x32: case 0x33: case 0x34: case 0x35:
            if (!m->xbusy) {
                int sh = off == 0x31 ? 32 : 8 * (0x35 - (int) off);
                t_uint64 mask = (off == 0x31 ? 0xFULL : 0xFFULL) << sh;

                m->xaddr = (m->xaddr & ~mask) | (((t_uint64) val << sh) & mask);
            }
            break;
        default: break;
    }
}

/* Registers -------------------------------------------------------------------------------------------------------------------------- */

static int tag_byte (const mmu_t *m, int ring, int ent, int ph, uint8 *v)
{
    /* two entries A and B = A + 1 in 5 bytes: A(19:12) A(11:4) A(3:0)B(19:16) B(15:8) B(7:0) -- see the flat stream of 63F29.vhd */
    uint32 a = m->bank[ring][ent], b = m->bank[ring][ent + 1];

    switch (ph) {
        case 0: *v = (uint8) (a >> 12); break;
        case 1: *v = (uint8) (a >> 4); break;
        case 2: *v = (uint8) (((a & 0xF) << 4) | ((b >> 16) & 0xF)); break;
        case 3: *v = (uint8) (b >> 8); break;
        default: *v = (uint8) b; break;
    }
    return 0;
}

static int mmu_rd (void *ctx, uint32 off, uint8 *val)
{
    mmu_t *m = (mmu_t *) ctx;
    t_uint64 t = m->cyc + (m->tot ? m->tot : 1);

    *val = 0;
    latch (m, t);
    if (off == 0) *val = m->ring;
    else if (off == 1) *val = (uint8) fuse_val (m, t);
    else if (off == 2) *val = m->status;
    else if (off == 3) *val = m->maxring;
    else if (off >= 4 && off < 8) *val = (uint8) (m->tag_stg >> (24 - 8 * (off - 4)));
    else if (off >= 8 && off < 12) *val = (uint8) (m->faddr >> (24 - 8 * (off - 8)));
    else if (off == 12) *val = NENT;
    else if (off >= 0x20 && off < 0x38) engine_rd (m, off, val);
    else if (!legacy) *val = 0xFF;                      /* not decoded (the PAYLOAD registers too) */
    else if (m->cur > (m->maxring & 3) && (off >= 0x600 || (off >= 256 && off < 256 + 10 * NENT))) *val = 0xFF;
    else if ((off >> 9) == 3) {                         /* $600-$7FF: ages, A(8:7) ring, A(6:0) entry */
        if ((off & 0x7F) < NENT)
            *val = m->lru[(off >> 7) & 3][off & 0x7F];
    } else if (off >= 0x800) {                          /* payloads */
        int e = (off >> 2) & 0x7F;

        if (e < NENT)
            *val = (uint8) (m->pay[(off >> 9) & 3][e] >> (24 - 8 * (off & 3)));
    } else if (off >= 256 && off < 256 + 10 * NENT) {   /* flat stream of tags */
        uint32 f = off - 256, pair = f / 5;

        tag_byte (m, (int) (pair / (NENT / 2)), (int) ((pair % (NENT / 2)) * 2), (int) (f % 5), val);
    }
    return 0;
}

static int victim (const mmu_t *m, int ring, uint32 tag)
{
    int i, best = -1, free_i = -1, dup = -1;

    for (i = 0; i < NENT; i++) {
        uint32 p = m->pay[ring][i];

        if (m->bank[ring][i] == tag && !is_free (p) && dup < 0)
            dup = i;
        if (is_free (p) && free_i < 0)
            free_i = i;
        if (!(p & (1u << 27)) && (best < 0 || m->lru[ring][i] > m->lru[ring][best]))
            best = i;                                   /* the oldest that is not always mapped, the lowest index on a tie */
    }
    return dup >= 0 ? dup : free_i >= 0 ? free_i : best;
}

static int mmu_wr (void *ctx, uint32 off, uint8 val)
{
    mmu_t *m = (mmu_t *) ctx;
    t_uint64 t = m->cyc + (m->tot ? m->tot : 1);
    int rc;

    latch (m, t);
    rc = m->cur;
    if (off == 0) { if (rc == 0) m->ring = val; }
    else if (off == 1) { if (rc == 0) m->sw = t + val + 1; }
    else if (off == 2) { if (rc == 0) m->status = val; }
    else if (off == 3) { if (rc == 0) m->maxring = val; }
    else if (off >= 4 && off < 8) {
        if (rc <= (m->maxring & 3)) {
            int sh = 24 - 8 * (int) (off - 4);

            m->tag_stg = (m->tag_stg & ~(0xFFu << sh)) | ((uint32) val << sh);
        }
    } else if (off >= 0x20 && off < 0x38) {
        if (rc <= (m->maxring & 3))
            engine_wr (m, off, val);
    } else if ((off >= 0x010 && off < 0x020) || (legacy && off >= 0x800)) {   /* PAYLOAD: bytes 0-2 stage, byte 3 commits */
        int ring = off < 0x20 ? (int) ((off >> 2) & 3) : (int) ((off >> 9) & 3), sh = 24 - 8 * (int) (off & 3);

        if (rc <= (m->maxring & 3)) {
            int ok = 0, v = -1;

            if ((off & 3) == 3) {
                v = victim (m, m->ring_stg, m->tag_stg >> 12);
                ok = v >= 0 && m->ring_stg == ring;
                if (ok) {
                    int k;

                    for (k = 0; k < NENT; k++)
                        if (k != v && m->lru[ring][k] != 0xFF)
                            m->lru[ring][k]++;
                    m->bank[ring][v] = m->tag_stg >> 12;
                    m->pay[ring][v] = (m->pay_stg & 0xFFFFFF00u) | val;
                    m->lru[ring][v] = 0;
                    m->status &= (uint8) ~0x40;
                } else
                    m->status = (uint8) ((m->status | 0x40 ) & ~0x30) | (uint8) (ring << 4);
            }
            m->ring_stg = ring;
            if ((off & 3) != 3)
                m->pay_stg = (m->pay_stg & ~(0xFFu << sh)) | ((uint32) val << sh);
            else
                m->pay_stg = (m->pay_stg & 0xFFFFFF00u) | val;
        }
    } else if (legacy && (off >> 9) == 3) {
        if (rc <= (m->maxring & 3) && (off & 0x7F) < NENT)
            m->lru[(off >> 7) & 3][off & 0x7F] = val;
    } else if (legacy && off >= 256 && off < 256 + 10 * NENT) {
        if (rc <= (m->maxring & 3)) {
            uint32 f = off - 256, pair = f / 5;
            int ring = (int) (pair / (NENT / 2)), a = (int) ((pair % (NENT / 2)) * 2), ph = (int) (f % 5);
            uint32 *ta = &m->bank[ring][a], *tb = &m->bank[ring][a + 1];

            switch (ph) {
                case 0: *ta = (*ta & 0x00FFFu) | ((uint32) val << 12); break;
                case 1: *ta = (*ta & 0xFF00Fu) | ((uint32) val << 4); break;
                case 2: *ta = (*ta & 0xFFFF0u) | (val >> 4); *tb = (*tb & 0x0FFFFu) | ((uint32) (val & 0xF) << 16); break;
                case 3: *tb = (*tb & 0xF00FFu) | ((uint32) val << 8); break;
                default: *tb = (*tb & 0xFFF00u) | val; break;
            }
        }
    }
    return 0;
}

static t_stat mmu_reset (DEVICE *dptr)
{
    int k;

    memset (mm, 0, sizeof (mm));
    for (k = 0; k < MAXSLOTS; k++)                      /* RESET: the valid bits of the store are cleared */
        store[k].valid = 0;
    for (k = 0; k < M63_MAXCORES; k++) {
        sim_cancel (&mmu_unit[k]);
        reserved_slot[k] = -1;
        m63f09_io_register (MMU_BASE + (t_uint64) k * MMU_STRIDE, 0x1000, mmu_rd, mmu_wr, &mm[k], &mmu_dev);
    }
    return SCPE_OK;
}

static t_stat mmu_set_legacy (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    legacy = val;
    return SCPE_OK;
}

static t_stat mmu_show_legacy (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, legacy ? "windows $100-$FFF and compact map" : "compact map only (no windows)");
    return SCPE_OK;
}

static t_stat mmu_set_slots (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value n;

    if (!cptr)
        return SCPE_ARG;
    n = get_uint (cptr, 10, MAXSLOTS, &r);
    if (r != SCPE_OK)
        return r;
    nslots = (int) n;
    return SCPE_OK;
}

static t_stat mmu_show_slots (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    int i, n = 0;

    for (i = 0; i < nslots; i++)
        n += store[i].valid;
    fprintf (st, "context store %d slots, %d used", nslots, n);
    return SCPE_OK;
}

UNIT mmu_unit[M63_MAXCORES] = {
    { UDATA (&ctx_xfer_done, 0, 0) }, { UDATA (&ctx_xfer_done, 0, 0) }, { UDATA (&ctx_xfer_done, 0, 0) }, { UDATA (&ctx_xfer_done, 0, 0) },
    { UDATA (&ctx_xfer_done, 0, 0) }, { UDATA (&ctx_xfer_done, 0, 0) }, { UDATA (&ctx_xfer_done, 0, 0) }, { UDATA (&ctx_xfer_done, 0, 0) }
};

MTAB mmu_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 1, "LEGACY", "LEGACY", &mmu_set_legacy, &mmu_show_legacy, NULL,
      "Old windows of the tables $100-$FFF too (LEGACY_WINDOWS = true, not the SoC)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, NULL, "NOLEGACY", &mmu_set_legacy, NULL, NULL, "Compact map only (LEGACY_WINDOWS = false, as the SoC, default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_VALR, 0, "SLOTS", "SLOTS=n", &mmu_set_slots, &mmu_show_slots, NULL,
      "Slots of the context store of the BAC (256 in the SoC)" },
    { 0 }
};

REG mmu_reg[] = {
    { HRDATAD (RING0, mm[0].ring, 8, "core 0: RING register (bit 7 MMU enabled, bits 1-0 ring asked)") },
    { HRDATAD (STATUS0, mm[0].status, 8, "core 0: STATUS") },
    { HRDATAD (FAULTADDR0, mm[0].faddr, 32, "core 0: FAULT_ADDR") },
    { HRDATAD (MAXRING0, mm[0].maxring, 8, "core 0: MAXRING") },
    { DRDATAD (CURRENT0, mm[0].cur, 2, "core 0: ring that translates now (CURRENT_RING)") },
    { DRDATAD (FUSEEND0, mm[0].sw, 64, "core 0: first cycle with FUSE = 0") },
    { DRDATAD (CYCLES0, mm[0].cyc, 64, "core 0: cycles executed") },
    { DRDATAD (PFENTRY0, mm[0].pf_entry, 3, "core 0: first instruction of a fault handler to come") },
    { HRDATAD (CTXST0, mm[0].ctx_st, 8, "core 0: CTX_STATUS") },
    { HRDATAD (TASKCUR0, mm[0].task_cur, 16, "core 0: TASK_CUR") },
    { HRDATAD (TASKNEXT0, mm[0].task_next, 16, "core 0: TASK_NEXT") },
    { HRDATAD (XSTATUS0, mm[0].xstatus, 8, "core 0: CTX_XSTATUS") },
    { NULL }
};

DEVICE mmu_dev = {
    "MMU", mmu_unit, mmu_reg, mmu_mod, M63_MAXCORES, 16, 4, 1, 16, 8,
    NULL, NULL, &mmu_reset, NULL, NULL, NULL, NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
