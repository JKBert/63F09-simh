/* m63f09_cpu.c: 63F09 CPU simulator (state, physical memory, SCP glue)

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

   M0: the state, the memory map, the reset by the vector, the symbolic display and the loaders exist; the instruction set
   (M1 and after) does not: sim_instr() fetches and decodes, then stops with "not implemented" on the first instruction.

   The state of a core is the registers of m63f09_core_t.  Registers:
       PC S U X Y V          32 bits (16 in a 16-bit state)
       A B E F               8 bits  (D = A:B, W = E:F, Q = D:W, O = Q:V are pseudo-registers)
       DP                    direct page, 8 bits;  DS: 16 bits (63F09 only)
       CC MD                 condition codes, mode register (bit 0 native, bit 4 32 bits, bit 5 FPU)
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"
#include "sim_timer.h"

m63f09_core_t m63f09_cores[M63_MAXCORES];

uint8 m63f09_rom_mem[PA_ROM_SIZE];                     /* also read directly by m63f09_exec.c (m63f09_fast_rd) */
#define rom_mem m63f09_rom_mem
static int    rom_writable;                             /* SET CPU ROMWR: test aid, the 16-bit states only see the ROM */
uint8 m63f09_ram_mem[PA_RAM_SIZE];
#define ram_mem m63f09_ram_mem
static uint8 *ext_mem = NULL;                           /* external memory (64-bit side), at ext_base */
static t_uint64 ext_size = 0;
static t_addr ext_base = 0;                             /* $0:0000:0000, the place of the memory ; SET CPU EXTBASE moves it */

/* The core whose registers the CPU device shows (SET CPU VIEW=n | AUTO) : SCP reads and writes a copy of its registers (vshadow),
   refreshed at each stop, reset, load and change of view ; when the simulation starts again, only the registers that DEPOSIT changed
   (vshadow differs from vsnap, the copy as it was refreshed) go back to the core, so that what changed the core in between (a load, a
   pin of the BAC, gdb) is kept.  AUTO : the core that stopped. */
/* MD(31:8) at the reset.  Owner's decision of 2026-11-30 (option A) : $FFFFFF, every EIRQ masked until ENI or a write of the mask (63F09.vhd
   of the private tree md_reset_20261130) ; 0 (every EIRQ open) is what the rtl/ of the owner does until that change is installed there. */
#ifndef M63_RESET_IMASK
#define M63_RESET_IMASK 0xFFFFFF
#endif

static int view = 0, view_auto = 0;
static m63f09_core_t vshadow, vsnap;

static int view_core (void)
{
    int k = view_auto ? m63f09_cur : view;

    return (k >= 0 && k < m63f09_ncores) ? k : 0;
}

void m63f09_view_sync (void)
{
    vshadow = vsnap = m63f09_cores[view_core ()];
}

#define VIEW_IN(f) if (vshadow.f != vsnap.f) c->f = vshadow.f
static void view_in (void)
{
    m63f09_core_t *c = &m63f09_cores[view_core ()];

    VIEW_IN (pc); VIEW_IN (s); VIEW_IN (u); VIEW_IN (x); VIEW_IN (y); VIEW_IN (v);
    VIEW_IN (a); VIEW_IN (b); VIEW_IN (e); VIEW_IN (f); VIEW_IN (dp); VIEW_IN (ds);
    VIEW_IN (cc); VIEW_IN (md); VIEW_IN (imask); VIEW_IN (irq_lines); VIEW_IN (nmi_pend); VIEW_IN (wait); VIEW_IN (s_loaded);
    vsnap = vshadow;
}

/* Interleaving of the cores (SET CPU INTERLEAVE, m63f09_co.c) and its pseudo-random generator (xorshift64*, SET CPU SEED : the
   generator starts again from the seed at each reset, so a run is reproducible) */
int m63f09_interleave = 0;
static t_uint64 seed = 1, rnd = 1;
static int threads = 0;                                 /* SET CPU THREADS : one host thread per core (m63f09_mt.c) */

/* Architecture used by the disassembler: 0 = the one of the current MD, else an M63_OPCODE_ARCH_* bit */
static uint16 dis_arch = 0;

uint16 m63f09_arch_of_md (uint8 md)
{
    if (md & MD_32)
        return (md & MD_FPU) ? M63_OPCODE_ARCH_63F09_32BITS_FPU : M63_OPCODE_ARCH_63F09_32BITS;
    if (md & MD_NATIVE)
        return M63_OPCODE_ARCH_6309;
    return M63_OPCODE_ARCH_6809;
}

uint16 m63f09_dis_arch (void)
{
    return dis_arch ? dis_arch : m63f09_arch_of_md (m63f09_cores[view_core ()].md);
}

/* Physical memory ----------------------------------------------------------------------------------------------- */

t_uint64 m63f09_cpu_hz = 100000000ULL;
__thread uint32 m63f09_io_count = 0;                    /* accesses that were not to memory (devices, windows of the AMC) */
static t_uint64 icount = 0;                             /* instructions executed, every core (register ICOUNT) */

#define M63_MAXIO   32
static struct { t_addr base; uint32 size; m63f09_io_rd_t rd; m63f09_io_wr_t wr; void *ctx; DEVICE *dev; } io_tab[M63_MAXIO];
static int io_n = 0;

void m63f09_io_register (t_addr base, uint32 size, m63f09_io_rd_t rd, m63f09_io_wr_t wr, void *ctx, DEVICE *dev)
{
    int i;

    for (i = 0; i < io_n; i++)
        if (io_tab[i].base == base)
            break;
    if (i == io_n) {
        if (io_n >= M63_MAXIO)
            return;
        io_n++;
    }
    io_tab[i].base = base; io_tab[i].size = size; io_tab[i].rd = rd; io_tab[i].wr = wr; io_tab[i].ctx = ctx; io_tab[i].dev = dev;
}

/* SET <device> DEBUG=REG : one line per register access (the core, the PC of its instruction, the physical address and the offset in the
   region of the device ; "no register" when nothing answers there) */
static void io_trace (int k, t_addr pa, int wr, uint8 v, int r)
{
    const m63f09_core_t *c = &m63f09_cores[m63f09_cur];

    sim_debug (M63_DBG_REG, io_tab[k].dev, "core %d PC %08X %s %09" LL_FMT "X (+%03X) %02X%s\n", m63f09_cur, c->pc,
               wr ? "write" : "read ", (t_uint64) pa, (uint32) (pa - io_tab[k].base), v, r ? " (no register)" : "");
}

static int io_find (t_addr pa)
{
    int i;

    for (i = 0; i < io_n; i++)
        if (pa >= io_tab[i].base && pa < io_tab[i].base + io_tab[i].size)
            return i;
    return -1;
}

static uint8 *map_byte (t_addr pa, int for_write_dbg, int for_write)
{
    pa &= PA_MASK;
    if (pa >= PA_ROM_BASE)
        return (for_write && !for_write_dbg && !rom_writable) ? NULL : &rom_mem[pa - PA_ROM_BASE];
    if (pa >= PA_RAM_BASE && pa < PA_RAM_BASE + PA_RAM_SIZE)
        return &ram_mem[pa - PA_RAM_BASE];
    if (pa < PA_RAM_BASE && m63f09_amc_any && m63f09_amc_byte_side (pa))  /* a byte window of the AMC (m63f09_amc.c) */
        return for_write_dbg ? m63f09_amc_byte_ptr_dbg (pa) : m63f09_amc_byte_ptr (pa);
    if (pa < PA_RAM_BASE && m63f09_comp_link && !(m63f09_amc_any && m63f09_amc_window (pa) >= 0))
        return m63f09_comp_ptr (m63f09_comp_alias (pa));    /* outside the windows : the link */
    if (ext_mem && pa >= ext_base && pa - ext_base < ext_size)
        return &ext_mem[pa - ext_base];
    if (for_write_dbg && pa < PA_RAM_BASE)              /* loader and DEPOSIT : a memory or the NOR of the byte side, no window */
        return m63f09_amc_byte_ptr_dbg (pa);
    return NULL;                                        /* devices and MMU registers */
}

uint8 *m63f09_host_ptr (t_addr pa, int wr)
{
    return map_byte (pa, 0, wr);
}

int m63f09_read8 (t_addr pa, uint8 *val)
{
    uint8 *p = map_byte (pa, 0, 0);
    int k;

    if (p) {
        *val = __atomic_load_n (p, __ATOMIC_ACQUIRE);   /* another core may write it (m63f09_mt.c) */
        return 0;
    }
    if (m63f09_mt_active && !m63f09_mt_held) {          /* a device, from a core in its own thread : the monitor */
        int how = m63f09_mt_io_begin (pa, 0), r = m63f09_read8 (pa, val);

        m63f09_mt_io_end (how);
        return r;
    }
    m63f09_io_count++;                                  /* not memory : the fast loop of sim_instr gives the hand back */
    if ((pa & PA_MASK) < PA_RAM_BASE && m63f09_amc_any && m63f09_amc_byte_side (pa & PA_MASK))
        return m63f09_amc_byte_rd (pa & PA_MASK, val);  /* byte side : the NOR, or $FF (no memory there) */
    if ((pa & PA_MASK) < PA_RAM_BASE && m63f09_comp_link && !(m63f09_amc_any && m63f09_amc_window (pa & PA_MASK) >= 0))
        return m63f09_comp_rd (m63f09_comp_alias (pa & PA_MASK), val);                       /* registers of the companion, or out of its memory */
    k = io_find (pa & PA_MASK);
    if (k >= 0 && io_tab[k].rd) {
        int r = io_tab[k].rd (io_tab[k].ctx, (uint32) ((pa & PA_MASK) - io_tab[k].base), val);

        if (io_tab[k].dev && (io_tab[k].dev->dctrl & M63_DBG_REG))
            io_trace (k, pa & PA_MASK, 0, *val, r);
        return r;
    }
    return 1;
}

int m63f09_write8 (t_addr pa, uint8 val)
{
    uint8 *p = map_byte (pa, 0, 1);
    int k;

    if (p) {
        __atomic_store_n (p, val, __ATOMIC_RELEASE);
        return 0;
    }
    if (m63f09_mt_active && !m63f09_mt_held) {
        int how = m63f09_mt_io_begin (pa, 1), r = m63f09_write8 (pa, val);

        m63f09_mt_io_end (how);
        return r;
    }
    m63f09_io_count++;
    if ((pa & PA_MASK) < PA_RAM_BASE && m63f09_amc_any && m63f09_amc_byte_side (pa & PA_MASK))
        return m63f09_amc_byte_wr (pa & PA_MASK, val);  /* byte side : the NOR, or lost (no memory there) */
    if ((pa & PA_MASK) < PA_RAM_BASE && m63f09_comp_link && !(m63f09_amc_any && m63f09_amc_window (pa & PA_MASK) >= 0))
        return m63f09_comp_wr (m63f09_comp_alias (pa & PA_MASK), val);                       /* registers of the companion, or out of its memory */
    k = io_find (pa & PA_MASK);
    if (k >= 0 && io_tab[k].wr) {
        int r = io_tab[k].wr (io_tab[k].ctx, (uint32) ((pa & PA_MASK) - io_tab[k].base), val);

        if (io_tab[k].dev && (io_tab[k].dev->dctrl & M63_DBG_REG))
            io_trace (k, pa & PA_MASK, 1, val, r);
        return r;
    }
    /* a write to the ROM is dropped by the hardware: it is not an error (map_byte refuses it for a normal write) */
    if ((pa & PA_MASK) >= PA_ROM_BASE)
        return 0;
    return 1;
}

int m63f09_write8_dbg (t_addr pa, uint8 val)
{
    uint8 *p = map_byte (pa, 1, 1);

    if (!p)
        return 1;
    *p = val;
    return 0;
}

/* Logical address of a core seen as a physical one: with the MMU off the physical address is 0xF followed by the 32-bit
   address; in a 16-bit state the address is forced into the 0xFFFF segment (63F09.vhd). */
static t_addr fetch_pa (const m63f09_core_t *c, uint32 pc)
{
    return PA_PREFIX | ((c->md & MD_32) ? pc : (0xFFFF0000u | (pc & 0xFFFF)));
}

/* Debugger reads: memory only (a device register is never read, a read could change it), through the MMU of the core without any
   effect on it */
int m63f09_peek_bytes (const m63f09_core_t *c, uint32 la, uint8 *buf, int n)
{
    int k;

    for (k = 0; k < n; k++) {
        uint32 a = la + (uint32) k;
        t_uint64 pa;
        uint8 *p;

        if (!(c->md & MD_32))
            a = 0xFFFF0000u | (a & 0xFFFF);
        if (m63f09_mmu_peek (c, a, &pa))
            break;
        p = map_byte ((t_addr) pa, 1, 0);
        if (!p)
            break;
        buf[k] = *p;
    }
    return k;
}

/* Debugger writes (gdb): memory only, through the MMU of the core without any effect on it ; the ROM can be written (as DEPOSIT).
   Returns how many bytes were written. */
int m63f09_poke_bytes (const m63f09_core_t *c, uint32 la, const uint8 *buf, int n)
{
    int k;

    for (k = 0; k < n; k++) {
        uint32 a = la + (uint32) k;
        t_uint64 pa;
        uint8 *p;

        if (!(c->md & MD_32))
            a = 0xFFFF0000u | (a & 0xFFFF);
        if (m63f09_mmu_peek (c, a, &pa))
            break;
        p = map_byte ((t_addr) pa, 1, 1);
        if (!p)
            break;
        *p = buf[k];
    }
    return k;
}

int m63f09_step_core = -1;                              /* gdb : the run stops after one instruction of this core */

/* SCP interface -------------------------------------------------------------------------------------------------- */

/* EXAMINE : a physical address ; with -V a logical address of the core whose registers the CPU device shows (SET CPU VIEW), translated
   by its MMU and its state, memory only.  The display of the PC at a stop of SCP (STEP, Ctrl-E) uses -V. */
static t_stat cpu_ex (t_value *vptr, t_addr addr, UNIT *uptr, int32 sw)
{
    uint8 v;

    if (sw & SWMASK ('V')) {
        if (addr > 0xFFFFFFFFu || m63f09_peek_bytes (&m63f09_cores[view_core ()], (uint32) addr, &v, 1) != 1)
            return SCPE_NXM;
    }
    else if (addr > PA_MASK || m63f09_read8 (addr, &v))
        return SCPE_NXM;
    if (vptr)
        *vptr = v;
    return SCPE_OK;
}

/* History : one entry per instruction executed (SET CPU HISTORY=n, SHOW CPU HISTORY[=n]) : the core, its cycle count, the PC and the
   bytes of the instruction (read before it runs), the registers after it */
typedef struct {
    uint8 core, md, len, cc, a, b, e, f, dp;
    uint16 ds;
    uint32 pc, x, y, u, s, v;
    t_uint64 now;
    uint8 ins[M63_MAXINSN];
} hist_t;

#define HIST_MAX    1000000

static hist_t *hist = NULL;
static int32 hist_n = 0, hist_p = 0;                    /* size, next entry */
static t_uint64 hist_count = 0;                         /* entries written since the history was set */

static hist_t *hist_begin (const m63f09_core_t *c)
{
    hist_t *h = &hist[hist_p];

    h->core = c->id;
    h->md = c->md;
    h->pc = c->pc;
    h->len = (uint8) m63f09_peek_bytes (c, c->pc, h->ins, M63_MAXINSN);
    if (++hist_p >= hist_n)                             /* the order of the history is the order in which the instructions began */
        hist_p = 0;
    hist_count++;
    return h;
}

static void hist_end (hist_t *h, const m63f09_core_t *c)
{
    h->cc = c->cc; h->a = c->a; h->b = c->b; h->e = c->e; h->f = c->f; h->dp = c->dp; h->ds = c->ds;
    h->x = c->x; h->y = c->y; h->u = c->u; h->s = c->s; h->v = c->v;
    h->now = c->now;
}

static t_stat cpu_set_view (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value v;

    if (cptr == NULL || *cptr == 0)
        return SCPE_ARG;
    view_in ();                                         /* what DEPOSIT changed goes to the core shown until now */
    if (MATCH_CMD (cptr, "AUTO") == 0)
        view_auto = 1;
    else {
        v = get_uint (cptr, 10, M63_MAXCORES - 1, &r);
        if (r != SCPE_OK || (int) v >= m63f09_ncores)
            return sim_messagef (SCPE_ARG, "VIEW=AUTO or a core number, 0 to %d\n", m63f09_ncores - 1);
        view = (int) v;
        view_auto = 0;
    }
    m63f09_view_sync ();
    return SCPE_OK;
}

static t_stat cpu_show_view (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    if (view_auto)
        fprintf (st, "registers of the core that stopped (now core %d)\n", view_core ());
    else
        fprintf (st, "registers of core %d\n", view);
    return SCPE_OK;
}

static t_stat cpu_set_interleave (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    if (cptr == NULL || *cptr == 0)
        return SCPE_ARG;
    if (MATCH_CMD (cptr, "INSTRUCTION") == 0)
        m63f09_interleave = 0;
    else if (MATCH_CMD (cptr, "ACCESS") == 0)
        m63f09_interleave = 1;
    else if (MATCH_CMD (cptr, "RANDOM") == 0)
        m63f09_interleave = 2;
    else
        return sim_messagef (SCPE_ARG, "INTERLEAVE=INSTRUCTION|ACCESS|RANDOM\n");
    rnd = seed;
    return SCPE_OK;
}

static t_stat cpu_show_interleave (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    static const char *name[] = { "between instructions", "between bus accesses, by the time of each core",
                                  "between bus accesses, at random" };

    fprintf (st, "interleave %s", name[m63f09_interleave]);
    if (m63f09_interleave == 2)
        fprintf (st, ", seed %" LL_FMT "u", (t_uint64) seed);
    fputc ('\n', st);
    return SCPE_OK;
}

static t_stat cpu_set_seed (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value v;

    if (cptr == NULL)
        return SCPE_ARG;
    v = get_uint (cptr, 10, 0xFFFFFFFFu, &r);
    if (r != SCPE_OK || v == 0)
        return sim_messagef (SCPE_ARG, "SEED=n : 1 to 4294967295\n");
    seed = rnd = (t_uint64) v;
    return SCPE_OK;
}

static t_stat cpu_set_threads (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    if (cptr != NULL)
        return SCPE_ARG;
    threads = val;
    return SCPE_OK;
}

static t_stat cpu_show_threads (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, threads ? "one host thread per core (not reproducible)\n" : "cores interleaved in one host thread\n");
    return SCPE_OK;
}

static t_stat cpu_set_hist (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    int32 n;

    if (cptr == NULL) {                                 /* SET CPU HISTORY : clears the entries */
        hist_p = 0;
        hist_count = 0;
        return SCPE_OK;
    }
    n = (int32) get_uint (cptr, 10, HIST_MAX, &r);
    if (r != SCPE_OK)
        return sim_messagef (SCPE_ARG, "HISTORY=n : 0 (off) to %d instructions\n", HIST_MAX);
    free (hist);
    hist = NULL;
    hist_n = hist_p = 0;
    hist_count = 0;
    if (n > 0) {
        hist = (hist_t *) calloc ((size_t) n, sizeof (hist_t));
        if (hist == NULL)
            return SCPE_MEM;
        hist_n = n;
    }
    return SCPE_OK;
}

static t_stat cpu_show_hist (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    t_stat r;
    int32 n = hist_n, k, i;

    if (hist_n == 0)
        return sim_messagef (SCPE_NOFNC, "History is off (SET CPU HISTORY=n)\n");
    if (desc != NULL) {                                 /* SHOW CPU HISTORY=n : the last n */
        n = (int32) get_uint ((const char *) desc, 10, (t_value) hist_n, &r);
        if (r != SCPE_OK || n == 0)
            return SCPE_ARG;
    }
    if ((t_uint64) n > hist_count)
        n = (int32) hist_count;
    fprintf (st, "C  cycles       PC        A  B  E  F  X        Y        U        S        V        DP DS   CC        instruction\n");
    for (k = n; k > 0; k--) {
        const hist_t *h;
        int w;

        i = hist_p - k;
        if (i < 0)
            i += hist_n;
        h = &hist[i];
        w = (h->md & MD_32) != 0;
        fprintf (st, "%u  %-12" LL_FMT "u %08X  %02X %02X %02X %02X %08X %08X %08X %08X %08X %02X %04X %c%c%c%c%c%c%c%c  ", h->core,
                 (t_uint64) h->now, h->pc, h->a, h->b, h->e, h->f, h->x, h->y, h->u, h->s, h->v, h->dp, h->ds,
                 (h->cc & 0x80) ? 'E' : '-', (h->cc & 0x40) ? 'F' : '-', (h->cc & 0x20) ? 'H' : '-', (h->cc & 0x10) ? 'I' : '-',
                 (h->cc & 0x08) ? 'N' : '-', (h->cc & 0x04) ? 'Z' : '-', (h->cc & 0x02) ? 'V' : '-', (h->cc & 0x01) ? 'C' : '-');
        if (h->len == 0)
            fprintf (st, "(not mapped)");
        else
            m63f09_disasm (st, (t_addr) h->pc, h->ins, h->len, m63f09_arch_of_md (h->md), w);
        fputc ('\n', st);
    }
    return SCPE_OK;
}

/* The end of the message of a stop of the simulator (a stop code of this simulator, not of SCP) : the core that stopped, its PC and the
   instruction there */
static t_bool cpu_fprint_stopped (FILE *st, t_stat reason)
{
    const m63f09_core_t *c = &m63f09_cores[m63f09_cur];
    uint8 b[M63_MAXINSN];
    int n = m63f09_peek_bytes (c, c->pc, b, M63_MAXINSN);

    if (m63f09_ncores > 1)
        fprintf (st, ", core %d", m63f09_cur);
    if (reason == STOP_WATCH)
        fprintf (st, ", %s %08X", c->whit == 'W' ? "write to" : "read of", c->waddr);
    fprintf (st, ", PC: %08X", c->pc);
    if (n > 0) {
        fprintf (st, " (");
        m63f09_disasm (st, (t_addr) c->pc, b, n, m63f09_arch_of_md (c->md), (c->md & MD_32) != 0);
        fprintf (st, ")");
    }
    fputc ('\n', st);
    return FALSE;
}

static t_stat cpu_dep (t_value val, t_addr addr, UNIT *uptr, int32 sw)
{
    if (addr > PA_MASK || m63f09_write8_dbg (addr, (uint8) val))
        return SCPE_NXM;
    return SCPE_OK;
}

extern DEVICE cpu_dev;

static DEBTAB reg_debug[] = {
    { "REG", M63_DBG_REG, "reads and writes of the registers of the device" },
    { NULL, 0, NULL }
};

static t_stat cpu_reset (DEVICE *dptr)
{
    int k;
    uint32 vec;

    sim_vm_fprint_stopped = &cpu_fprint_stopped;
    sim_vm_cmd = m63f09_cmds;
    for (k = 0; sim_devices[k] != NULL; k++)            /* every device : SET <device> DEBUG=REG (m63f09_read8, m63f09_write8) */
        if (sim_devices[k] != &cpu_dev && sim_devices[k]->debflags == NULL) {
            sim_devices[k]->flags |= DEV_DEBUG;
            sim_devices[k]->debflags = reg_debug;
        }
    {
        static int first = 1;                           /* test aid : M63F09_INTERLEAVE=ACCESS or RANDOM[:seed] is the default */
        const char *e = getenv ("M63F09_INTERLEAVE");
        const char *t = getenv ("M63F09_THREADS");      /* and M63F09_THREADS=1 : SET CPU THREADS */

        if (first && t != NULL && !strcmp (t, "1"))
            threads = 1;

        if (first && e != NULL) {
            if (!strncmp (e, "ACCESS", 6))
                m63f09_interleave = 1;
            else if (!strncmp (e, "RANDOM", 6)) {
                m63f09_interleave = 2;
                if (e[6] == ':' && atoi (e + 7) > 0)
                    seed = (t_uint64) atoi (e + 7);
            }
        }
        first = 0;
    }
    rnd = seed;
    for (k = 0; k < M63_MAXCORES; k++) {
        memset (&m63f09_cores[k], 0, sizeof (m63f09_core_t));
        m63f09_cores[k].id = (uint8) k;
        m63f09_cores[k].cc = CC_E | CC_F | CC_I;        /* as RESET_CC of 63F09.vhd ($D0) */
        m63f09_cores[k].imask = M63_RESET_IMASK;        /* MD(31:8) of RESET_MD ; V is not reset by the VHDL (undefined at
                                                           power-on), 0 here */
    }
    /* Reset vector: 16 bits at 0xFFFFFFFE, the core puts 0xFFFF in front.  The loaders fill the ROM before this is called. */
    vec = ((uint32) rom_mem[PA_RESET_VEC - (PA_ROM_BASE & 0xFFFFFFFFULL)] << 8) | rom_mem[PA_RESET_VEC + 1 - (PA_ROM_BASE & 0xFFFFFFFFULL)];
    for (k = 0; k < M63_MAXCORES; k++)                  /* every core starts from the same vector (the BAC starts cores 1..7 later) */
        m63f09_cores[k].pc = 0xFFFF0000u | vec;
    sim_brk_types = SWMASK ('E') | M63_WATCH_TYPES;     /* E : execution ; R, W : data read or written (watchpoints) */
    sim_brk_dflt = SWMASK ('E');
    m63f09_view_sync ();
    m63f09_mt_reset ();                                 /* a reset during a run with several threads (watchdog) */
    return SCPE_OK;
}

static t_stat cpu_boot (int32 unitno, DEVICE *dptr)
{
    return cpu_reset (dptr);                            /* "boot cpu" = reset, the PC comes from the reset vector */
}

static t_stat cpu_set_romwr (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    rom_writable = val;
    return SCPE_OK;
}

static t_stat cpu_show_romwr (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "ROM %s", rom_writable ? "writable (test aid)" : "read only");
    return SCPE_OK;
}

static t_stat cpu_set_extmem (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value mb;
    uint8 *p;

    if (!cptr)
        return SCPE_ARG;
    mb = get_uint (cptr, 10, 4095, &r);
    if (r != SCPE_OK)
        return r;
    if (ext_base + ((t_addr) mb << 20) > PA_RAM_BASE)
        return SCPE_ARG;
    p = (uint8 *) calloc ((size_t) (mb ? mb : 1) << 20, 1);
    if (!p)
        return SCPE_MEM;
    free (ext_mem);
    ext_mem = mb ? p : (free (p), NULL);
    ext_size = mb << 20;
    return SCPE_OK;
}

static t_stat cpu_show_extmem (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "external memory %llu MB at 0x%09llX", (unsigned long long) (ext_size >> 20), (unsigned long long) ext_base);
    return SCPE_OK;
}

/* SET CPU EXTBASE=hex : physical address of the external memory ($0:0000:0000 by default ; $F00000000 is where a core with its
   MMU off reads, a test aid for the programs that run without the MMU) */
static t_stat cpu_set_extbase (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value v;

    if (!cptr)
        return SCPE_ARG;
    v = get_uint (cptr, 16, PA_MASK, &r);
    if (r != SCPE_OK)
        return r;
    if ((t_addr) v + (ext_size ? ext_size : 1) > PA_RAM_BASE)
        return SCPE_ARG;
    ext_base = (t_addr) v;
    return SCPE_OK;
}

static t_stat cpu_set_freq (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value mhz;

    if (!cptr)
        return SCPE_ARG;
    mhz = get_uint (cptr, 10, 1000, &r);
    if (r != SCPE_OK || mhz == 0)
        return SCPE_ARG;
    m63f09_cpu_hz_base = (t_uint64) mhz * 1000000ULL;
    m63f09_bac_apply_speed ();
    return SCPE_OK;
}

static t_stat cpu_show_freq (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "core clock %llu MHz for N = 3, now %.3f MHz (SYSCLK of the peripherals 24 MHz)",
             (unsigned long long) (m63f09_cpu_hz_base / 1000000ULL), (double) m63f09_cpu_hz / 1e6);
    return SCPE_OK;
}

static t_stat cpu_set_cores (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value n;

    if (!cptr)
        return SCPE_ARG;
    n = get_uint (cptr, 10, M63_MAXCORES, &r);
    if (r != SCPE_OK || n == 0)
        return SCPE_ARG;
    m63f09_ncores = (int) n;
    return SCPE_OK;
}

static t_stat cpu_show_cores (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    int k;

    fprintf (st, "%d cores", m63f09_ncores);
    if (val) {
        for (k = 0; k < m63f09_ncores; k++) {
            const m63f09_core_t *c = &m63f09_cores[k];

            fprintf (st, "\n  core %d %-7s PC=%08X S=%08X U=%08X X=%08X Y=%08X V=%08X D=%02X%02X W=%02X%02X CC=%02X MD=%02X%s cycles=%llu", k,
                     m63f09_bac_started (k) ? "started" : "stopped", c->pc, c->s, c->u, c->x, c->y, c->v, c->a, c->b, c->e, c->f, c->cc, c->md,
                     c->wait == WAIT_CWAI ? " CWAI" : c->wait == WAIT_SYNC ? " SYNC" : "", (unsigned long long) c->now);
        }
        if (m63f09_bac_lock_owner () >= 0)
            fprintf (st, "\n  LOCK held by core %d", m63f09_bac_lock_owner ());
    }
    return SCPE_OK;
}

static const struct { const char *name; uint16 arch; } dis_choices[] = {
    { "AUTO", 0 }, { "6809", M63_OPCODE_ARCH_6809 }, { "6309", M63_OPCODE_ARCH_6309 },
    { "63F09", M63_OPCODE_ARCH_63F09_32BITS }, { "63F09HF", M63_OPCODE_ARCH_63F09_32BITS_FPU }
};

static t_stat cpu_set_disasm (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    size_t i;

    if (!cptr)
        return SCPE_ARG;
    for (i = 0; i < sizeof (dis_choices) / sizeof (dis_choices[0]); i++)
        if (!strcasecmp (cptr, dis_choices[i].name)) {
            dis_arch = dis_choices[i].arch;
            return SCPE_OK;
        }
    return SCPE_ARG;
}

static t_stat cpu_show_disasm (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    size_t i;

    for (i = 0; i < sizeof (dis_choices) / sizeof (dis_choices[0]); i++)
        if (dis_choices[i].arch == dis_arch)
            fprintf (st, "disassembly as %s", dis_choices[i].name);
    return SCPE_OK;
}

UNIT cpu_unit = { UDATA (NULL, 0, 0) };

REG cpu_reg[] = {
    { HRDATAD (PC, vshadow.pc, 32, "program counter") },
    { HRDATAD (S,  vshadow.s,  32, "system stack pointer") },
    { HRDATAD (U,  vshadow.u,  32, "user stack pointer") },
    { HRDATAD (X,  vshadow.x,  32, "index register X") },
    { HRDATAD (Y,  vshadow.y,  32, "index register Y") },
    { HRDATAD (V,  vshadow.v,  32, "register V (32 bits in the 63F09 state)") },
    { HRDATAD (A,  vshadow.a,  8,  "accumulator A") },
    { HRDATAD (B,  vshadow.b,  8,  "accumulator B") },
    { HRDATAD (E,  vshadow.e,  8,  "accumulator E") },
    { HRDATAD (F,  vshadow.f,  8,  "accumulator F") },
    { HRDATAD (DP, vshadow.dp, 8,  "direct page") },
    { HRDATAD (DS, vshadow.ds, 16, "direct segment (63F09)") },
    { DRDATAD (ICOUNT, icount, 64, "instructions executed by every core since the start of the simulator"), REG_RO },
    { HRDATAD (CC, vshadow.cc, 8,  "condition codes EFHINZVC") },
    { HRDATAD (MD, vshadow.md, 8,  "mode: 01 native, 10 32 bits, 20 FPU") },
    { HRDATAD (IMASK, vshadow.imask, 24, "interrupt mask word (MD bits 31-8)") },
    { HRDATAD (IRQLINES, vshadow.irq_lines, 27, "asserted lines: bit 0 FIRQ, 1 IRQ, 2+i EIRQi") },
    { HRDATAD (NMIPEND, vshadow.nmi_pend, 1, "NMI latched") },
    { HRDATAD (WAIT, vshadow.wait, 2, "1 CWAI, 2 SYNC") },
    { HRDATAD (SLOADED, vshadow.s_loaded, 1, "S written (LDMD then traps)") },
    { NULL }
};

MTAB cpu_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "EXTMEM", "EXTMEM=n", &cpu_set_extmem, &cpu_show_extmem, NULL,
      "External memory (64-bit side) : size in MB, at EXTBASE ($0:0000:0000 by default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, NULL, "EXTBASE", &cpu_set_extbase, NULL, NULL,
      "EXTBASE=hex : physical address of the external memory (F00000000 : what a core sees with its MMU off, for tests)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 1, "ROMWR", "ROMWR", &cpu_set_romwr, &cpu_show_romwr, NULL,
      "Make the ROM writable (to test the 16-bit states, which only see the ROM)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, NULL, "NOROMWR", &cpu_set_romwr, NULL, NULL, "ROM read only (default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "FREQ", "FREQ=n", &cpu_set_freq, &cpu_show_freq, NULL,
      "Core clock in MHz (default 100): the time base of the peripherals" },
    { MTAB_XTD | MTAB_VDV | MTAB_VALR, 0, "CORES", "CORES=n", &cpu_set_cores, &cpu_show_cores, NULL,
      "Number of cores of the SoC, 1 to 8 (default 2, NCPUS of SoC.vhd)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, "STATE", NULL, NULL, &cpu_show_cores, NULL, "Registers of every core" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "VIEW", "VIEW={n|AUTO}", &cpu_set_view, &cpu_show_view, NULL,
      "The core whose registers EXAMINE / DEPOSIT and EXAMINE -V see (0 by default ; AUTO : the core that stopped)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "INTERLEAVE", "INTERLEAVE={INSTRUCTION|ACCESS|RANDOM}", &cpu_set_interleave,
      &cpu_show_interleave, NULL, "Where the cores interleave : between instructions (default), between bus accesses (by time, or at random)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, NULL, "SEED", &cpu_set_seed, NULL, NULL,
      "SEED=n : seed of INTERLEAVE=RANDOM (taken again at each reset)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 1, "THREADS", "THREADS", &cpu_set_threads, &cpu_show_threads, NULL,
      "One host thread per core (breakpoints, STEP, HISTORY, INTERLEAVE : interleaved)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, NULL, "NOTHREADS", &cpu_set_threads, NULL, NULL,
      "Cores interleaved in one thread, reproducible (default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "HISTORY", "HISTORY[=n]", &cpu_set_hist, &cpu_show_hist, NULL,
      "SET : keep the last n instructions (0 : off ; without n : clear) ; SHOW [=n] : the last n" },
    { MTAB_XTD | MTAB_VDV, 0, "IDLE", "IDLE", &sim_set_idle, &sim_show_idle, NULL,
      "While every core waits (CWAI, SYNC), sleep : the simulated time then does not go faster than the real one" },
    { MTAB_XTD | MTAB_VDV, 0, NULL, "NOIDLE", &sim_clr_idle, NULL, NULL, "Run the waits as fast as possible (default)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "DISASM", "DISASM={AUTO|6809|6309|63F09|63F09HF}", &cpu_set_disasm,
      &cpu_show_disasm, NULL, "CPU state used by examine -m (AUTO: the one of MD)" },
    { 0 }
};

DEVICE cpu_dev = {
    "CPU", &cpu_unit, cpu_reg, cpu_mod,
    1, 16, PA_BITS, 1, 16, 8,
    &cpu_ex, &cpu_dep, &cpu_reset, &cpu_boot, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};

/* Instruction loop ----------------------------------------------------------------------------------------------- */

/* The cores run interleaved, one instruction at a time: the started core with the smallest cycle count runs next, so every
   instruction is indivisible (the hardware can give the bus to another core between two bytes of a multibyte access: only LOCK makes
   that impossible, and it is the only case the simulator reproduces exactly).  While a core holds LOCK, it alone runs.  A core in
   CWAI/SYNC runs again when an interrupt can wake it; its time then joins the time of the system.  The simulator stops on a branch to
   itself (bra *, how the test programs end) when every started core spins or waits, and on CWAI/SYNC when no core can ever be woken. */

static t_uint64 sys_now;                                /* time of the system: the cycle count of the core that is the most behind */

/* SET CPU IDLE : the host sleeps as long as the cycles which pass while no core can run.  They are counted by milliseconds of the
   simulated clock, so that many short waits add up.  Without a calibrated timer of SIMH, sim_idle cannot be used.  Returns the
   cycles to let pass : no more than one millisecond at a time, the console stays answered. */
static int idle_wait (int cycles)
{
    static t_uint64 owed;
    t_uint64 ms = m63f09_cpu_hz / 1000;

    if (ms == 0)
        return cycles;
    if ((t_uint64) cycles > ms)
        cycles = (int) ms;
    owed += (t_uint64) cycles;
    while (owed >= ms) {
        sim_os_ms_sleep (1);
        owed -= ms;
    }
    return cycles;
}

static int runnable (m63f09_core_t *c)
{
    if (m63f09_sleeping ())
        return 0;
    if (c->wait && !m63f09_wake_pending (c))
        return 0;
    if (c->now < sys_now)
        c->now = sys_now;
    return 1;
}

static void report_unimpl (m63f09_core_t *c)
{
    uint8 buf[M63_MAXINSN];
    int n;

    for (n = 0; n < M63_MAXINSN; n++)
        if (m63f09_read8 (fetch_pa (c, c->pc + n), &buf[n]))
            break;
    sim_printf ("Not implemented or illegal (m63f09_exec.c:%d) at PC=%08X: ", m63f09_why, c->pc);
    m63f09_disasm (stdout, c->pc, buf, n, m63f09_arch_of_md (c->md), (c->md & MD_32) != 0);
    sim_printf ("\n");
}

static hist_t *hist_pend[M63_MAXCORES];                 /* history entry of the instruction in progress of each core */

static uint32 rand_below (uint32 n)
{
    rnd ^= rnd >> 12;
    rnd ^= rnd << 25;
    rnd ^= rnd >> 27;
    return (uint32) (((rnd * 0x2545F4914F6CDD1DULL) >> 32) % n);
}

/* The end of an instruction of core c : its time, the time of the system, the history, STEP */
static t_stat finish (m63f09_core_t *c, int r, int cycles, int32 *steps)
{
    int k = c->id;
    t_uint64 low;

    if (r == STOP_LOOP && m63f09_ncores > 1) {         /* one core spins: the others go on (the stop is decided by sim_instr) */
        c->spin = 1;
        r = 0;
        if (cycles < 1)
            cycles = 3;
    } else if (r == 0)
        c->spin = 0;
    icount++;
    if (hist_pend[k]) {
        c->now += (t_uint64) (cycles > 0 ? cycles : 1);
        hist_end (hist_pend[k], c);                     /* the cycle count after the instruction */
        c->now -= (t_uint64) (cycles > 0 ? cycles : 1);
        hist_pend[k] = NULL;
    }
    if (r) {
        m63f09_cur = k;
        if (r == STOP_UNIMPL)
            report_unimpl (c);
        return r;
    }
    if (c->wait && !m63f09_wake_pending (c) && cycles < 1)
        cycles = 1;
    c->now += (t_uint64) (cycles > 0 ? cycles : 1);
    low = c->now;                                       /* the new time of the system */
    for (k = 0; k < m63f09_ncores; k++) {
        m63f09_core_t *d = &m63f09_cores[k];

        if (m63f09_bac_started (k) && !(d->wait && !m63f09_wake_pending (d)) && d->now < low)
            low = d->now;
    }
    if (low > sys_now) {
        sim_interval -= (int32) (low - sys_now);
        sys_now = low;
    }
    if (c->whit) {                                      /* a watchpoint : the instruction is done, its time counted */
        m63f09_cur = c->id;
        return STOP_WATCH;
    }
    if (m63f09_step_core == (int) c->id) {
        m63f09_step_core = -1;
        return SCPE_STEP;
    }
    if (*steps > 0 && --*steps == 0)
        return SCPE_STEP;
    return SCPE_OK;
}

t_stat sim_instr (void)
{
    t_stat reason = SCPE_OK;
    int32 steps = 0;
    int k;

    /* STEP n counts instructions (of every core), not the time of the clock queue in which SCP would count it (cycles here) ;
       while no core can run, it counts cycles of that time */
    if (sim_step > 0 && !(sim_switches & SWMASK ('T'))) {
        steps = sim_step;
        sim_cancel_step ();
    }
    view_in ();                                         /* the registers changed by DEPOSIT */
    for (k = 0; k < m63f09_ncores; k++)
        m63f09_cores[k].whit = 0;

    /* SET CPU THREADS : what needs the cores one instruction at a time (STEP, breakpoints, history, INTERLEAVE, one core)
       stays with the interleaved scheduler below */
    if (threads && m63f09_ncores > 1 && steps == 0 && sim_step == 0 && m63f09_step_core < 0 && !m63f09_interleave
            && !hist_n && !sim_brk_summ) {
        reason = m63f09_mt_run (&sys_now, &icount);
        if (reason == STOP_UNIMPL)
            report_unimpl (&m63f09_cores[m63f09_cur]);
        m63f09_view_sync ();
        m63f09_gfx_flush ();
        return reason;
    }

    while (reason == SCPE_OK) {
        m63f09_core_t *c = NULL, *cand[M63_MAXCORES];
        int cycles = 1, r = 0, lk, idle = 1, spinning = 1, nc = 0, id;
        t_uint64 key = 0;

        if (sim_interval <= 0) {
            /* sim_process_event with a negative interval (an instruction of several cycles went past the event) advances sim_time to the
               next event even when it is not due (catch-up of scp.c): the overshoot is taken from the interval that follows instead */
            int32 debt = -sim_interval;

            sim_interval = 0;
            reason = sim_process_event ();
            sim_interval -= debt;
            if (reason != SCPE_OK)
                break;
        }
        lk = m63f09_bac_lock_owner ();
        if (lk >= 0 && m63f09_bac_started (lk)) {
            c = &m63f09_cores[lk];
            if (!m63f09_co_busy (lk) && !runnable (c))
                c = NULL;
        } else
            for (k = 0; k < m63f09_ncores; k++) {
                m63f09_core_t *d = &m63f09_cores[k];
                t_uint64 t;

                if (!m63f09_bac_started (k) || !(m63f09_co_busy (k) || runnable (d)))
                    continue;
                idle = 0;
                if (!d->spin)
                    spinning = 0;
                cand[nc++] = d;
                t = d->now + (m63f09_co_busy (k) ? m63f09_co_pos (k) : 0);   /* ACCESS : the place of its next access */
                if (!c || t < key) {
                    c = d;
                    key = t;
                }
            }
        if (m63f09_interleave == 2 && nc > 1)
            c = cand[rand_below ((uint32) nc)];
        if (!c) {                                       /* every started core waits: time passes until a device raises a line */
            m63f09_sleep_idle ();                       /* or the SoC sleeps (SLEEP_MODE of the BAC) */
            if (sim_clock_queue == QUEUE_LIST_END) {
                reason = STOP_WAIT;
                break;
            }
            cycles = sim_interval > 0 ? sim_interval : 1;
            if (steps > 0) {                            /* STEP while no core can run (sleep, every core waiting) : it */
                if (cycles > steps)                     /* counts the time that passes, as SCP does */
                    cycles = steps;
                steps -= cycles;
                if (steps == 0)
                    reason = SCPE_STEP;
            }
            else if (sim_idle_enab)
                cycles = idle_wait (cycles);
            sys_now += (t_uint64) cycles;
            sim_interval -= cycles;
            continue;
        }
        id = c->id;
        if (!idle && spinning) {
            reason = STOP_LOOP;
            m63f09_cur = id;
            break;
        }
        m63f09_cur = id;
        if (!m63f09_co_busy (id)) {                     /* a new instruction */
            if (sim_brk_summ && sim_brk_test (c->pc, SWMASK ('E'))) {
                reason = STOP_IBKPT;
                break;
            }
            if (hist_n)
                hist_pend[id] = hist_begin (c);
        }
        /* alone : no other core can run (one candidate, or this core holds LOCK) : no context, no yield (a core woken by an access of
           this instruction runs from the next one) */
        m63f09_co_alone = lk >= 0 || nc <= 1;
        if (m63f09_interleave && (m63f09_co_busy (id) || !m63f09_co_alone)) {
            if (!m63f09_co_run (id, c, &r, &cycles))
                continue;                               /* suspended before a bus access : the scheduler chooses again */
        }
        else if (nc == 1 && lk < 0 && !hist_n && steps == 0 && m63f09_step_core < 0) {
            /* Fast loop : this core is the only one that can run, it goes on without the scheduler until an event is due, a
               breakpoint, a stop, a wait (CWAI, SYNC), or an access to a device (the only way for an instruction to change who
               can run : the BAC, an interrupt line, a wake-up).  The time of the system is then the time of this core. */
            for (;;) {
                uint32 io0 = m63f09_io_count;

                cycles = 1;
                r = m63f09_step (c, &cycles);
                if (r || c->wait || c->whit)
                    break;
                icount++;
                c->spin = 0;
                c->now += (t_uint64) (cycles > 0 ? cycles : 1);
                if (c->now > sys_now) {
                    sim_interval -= (int32) (c->now - sys_now);
                    sys_now = c->now;
                }
                if (sim_interval <= 0 || m63f09_io_count != io0)
                    goto next;
                if (sim_brk_summ && sim_brk_test (c->pc, SWMASK ('E'))) {
                    reason = STOP_IBKPT;
                    goto next;
                }
            }
        }
        else
            r = m63f09_step (c, &cycles);
        reason = finish (c, r, cycles, &steps);
    next:;
    }

    /* A stop leaves every core between two instructions : the instructions in progress are finished, each as a whole */
    m63f09_co_drain = 1;
    for (k = 0; k < m63f09_ncores; k++)
        if (m63f09_co_busy (k)) {
            int cycles = 1, r = 0, cur = m63f09_cur;
            t_stat t;

            m63f09_cur = k;
            m63f09_co_run (k, &m63f09_cores[k], &r, &cycles);
            t = finish (&m63f09_cores[k], r, cycles, &steps);
            if (t == SCPE_OK || t == SCPE_STEP || t == STOP_LOOP)
                m63f09_cur = cur;                       /* the stop remains the one that was decided */
            else
                reason = t;                             /* an error of the finished instruction comes first */
        }
    m63f09_co_drain = 0;
    m63f09_view_sync ();
    m63f09_gfx_flush ();
    return reason;
}
