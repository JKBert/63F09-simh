/* m63f09_defs.h: 63F09 SoC simulator definitions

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

   The core state and the physical memory map are kept free of any SIMH call so that the functional core can be reused
   by another host later (see CLAUDE.md, "Architecture proposée").  Sources of truth: the VHDL of the SoC (SoC.vhd, 63F09.vhd)
   and the opcode table of binutils-gdb (m63f09_optab.h is generated from it by tools/gen_optab.py).
*/

#ifndef M63F09_DEFS_H_
#define M63F09_DEFS_H_

#include "sim_defs.h"
#include "m63f09_optab.h"

#define M63_MAXCORES    8

/* Physical addresses are 36 bits.  With the MMU off, the physical address of a core is 0xF followed by its 32-bit address
   (63F09.vhd: A <= x"F" & CPU_A), which is why the internal devices sit at 0xFFFFxxxxx. */
#define PA_BITS         36
#define PA_MASK         0xFFFFFFFFFULL
#define PA_PREFIX       0xF00000000ULL                  /* physical address of logical address 0 with the MMU off */

#define PA_ROM_BASE     0xFFFFF0000ULL                  /* ROM 27F512, 64 KB; vectors at 0xFFFFFFC0 - 0xFFFFFFFF */
#define PA_ROM_SIZE     0x10000
#define PA_DEV_BASE     0xFFFFE0000ULL                  /* peripherals, 4 KB pages: PIA F000, ACIA E000, PTM D000,
                                                           SPI C000, TWI B000, BAC A000, WDG 9000 */
#define PA_MMU_BASE     0xFFFFD0000ULL                  /* MMU0..MMU7 registers, 4 KB each */
#define PA_RAM_BASE     0xFFFFC0000ULL                  /* internal RAM 61F512, 64 KB */
#define PA_RAM_SIZE     0x10000

/* The ROM and the internal RAM, read and written directly by the instruction loop when the MMU does not translate (the most common
   access, ordinary memory with no side effect) : the byte at pa (not above PA_MASK), or NULL for anything else (devices, windows of
   the AMC, external memory : m63f09_read8 / m63f09_write8).  A write goes directly to the internal RAM only (the ROM is read-only). */
extern uint8 m63f09_rom_mem[PA_ROM_SIZE];
extern uint8 m63f09_ram_mem[PA_RAM_SIZE];

static inline uint8 *m63f09_fast_rd (t_uint64 pa)
{
    if (pa >= PA_ROM_BASE)
        return &m63f09_rom_mem[pa - PA_ROM_BASE];
    if (pa - PA_RAM_BASE < PA_RAM_SIZE)
        return &m63f09_ram_mem[pa - PA_RAM_BASE];
    return NULL;
}

static inline uint8 *m63f09_fast_wr (t_uint64 pa)
{
    return (pa - PA_RAM_BASE < PA_RAM_SIZE) ? &m63f09_ram_mem[pa - PA_RAM_BASE] : NULL;
}
#define PA_EXT_END      0xFFFFBFFFFULL                  /* external memory below this address */
#define PA_VECTORS      0xFFFFFFC0ULL                   /* low 32 bits of the interrupt vector table */
#define PA_RESET_VEC    0xFFFFFFFEULL                   /* reset vector: 16 bits, the CPU adds 0xFFFF in front */

/* MD register (LDMD): bit 0 native mode (6309), bit 4 32-bit mode (63F09), bit 5 FPU.  Reset: all zero (6809). */
#define MD_NATIVE       0x01
#define MD_32           0x10
#define MD_FPU          0x20
#define MD_FM           0x02                            /* FIRQ saves the whole state (like IRQ) */
#define MD_ED           0x04                            /* EIRQ on edge (0: on level) */
#define MD_IS           0x08                            /* an interrupt clears "S loaded" until S is used */
#define MD_IE           0x40                            /* last TRAP: illegal instruction (IE=1, DZ=0) */
#define MD_DZ           0x80                            /* last TRAP: division by 0 (DZ=1, IE=0), both: pagefault */

/* Condition codes */
#define CC_C            0x01
#define CC_V            0x02
#define CC_Z            0x04
#define CC_N            0x08
#define CC_I            0x10
#define CC_H            0x20
#define CC_F            0x40
#define CC_E            0x80

typedef struct {
    uint32 pc, s, u, x, y, v;                           /* 16 bits significant unless MD_32; V 16 bits on 6309 */
    uint8  a, b, e, f;                                  /* D = A:B, W = E:F, Q = D:W, O = Q:V (pseudo-registers) */
    uint8  dp;
    uint16 ds;
    uint8  cc, md;
    uint32 imask;                                       /* MD bits 31-8: interrupt mask word (ENI clears it, DII sets it) */
    uint8  s_loaded;                                    /* S has been written: LDMD is then refused (TRAP) and NMI is armed */
    uint8  wait;                                        /* 0 running, WAIT_CWAI or WAIT_SYNC */
    uint8  nmi_pend;                                    /* NMI edge latched */
    uint32 irq_lines;                                   /* asserted lines: bit 0 FIRQ, bit 1 IRQ, bit 2+i EIRQi */
    uint32 eirq_edge;                                   /* EIRQ falling edges latched (MD_ED) */
    t_uint64 fp[16];                                    /* FPU stack, fp[0] is the top (FP0); a single lives in the low 32 bits */
    uint8  fpcc;                                        /* bits 7-5 rounding mode (0 RNE 1 RTZ 2 RDN 3 RUP 4 RMM 7 DYN), bits 4-0 NV DZ OF UF NX */
    t_uint64 now;                                       /* cycles of this core (the scheduler of sim_instr runs the core that is behind) */
    uint8  spin;                                        /* the last instruction was a branch to itself (bra *) */
    uint8  id;                                          /* its number (set at the reset ; c - m63f09_cores costs a division) */
    uint8  whit;                                        /* a watchpoint was hit by the instruction : 'R' or 'W' (0 : none) */
    uint32 waddr;                                       /* its address (the form of a breakpoint address) */
    void   *pf_snap;                                    /* the copy a page fault of this instruction restores (NULL : MMU off) */
} __attribute__ ((aligned (64))) m63f09_core_t;         /* a cache line of its own : one host thread per core (m63f09_mt.c) */

extern m63f09_core_t m63f09_cores[M63_MAXCORES];

/* SCP stop codes (indexes of sim_stop_messages) */
#define STOP_HALT       1
#define STOP_IBKPT      2
#define STOP_UNIMPL     3
#define STOP_NXM        4
#define STOP_LOOP       5                               /* branch to self: the end of a test program */
#define STOP_WAIT       6                               /* CWAI/SYNC with no interrupt source able to wake the core */
#define STOP_RESET_REQ  7                               /* third page fault in a row : the hardware resets the core */
#define STOP_WATCH      8                               /* a watchpoint (BREAK -R / -W) : the instruction has been executed */
#define M63_WATCH_TYPES (SWMASK ('R') | SWMASK ('W'))
#define WAIT_CWAI       1
#define WAIT_SYNC       2

/* Interrupt lines (m63f09_exec.c): 0 FIRQ, 1 IRQ, 2+i EIRQi (i = 0..23), 26 NMI.  level = 1 asserts the line. */
#define M63_LINE_FIRQ   0
#define M63_LINE_IRQ    1
#define M63_LINE_EIRQ   2
#define M63_LINE_NMI    26
void m63f09_set_line (m63f09_core_t *c, int line, int level);
/* 1 when the core is waiting (CWAI/SYNC) and an interrupt would wake it */
int m63f09_wake_pending (m63f09_core_t *c);

/* Physical memory (m63f09_cpu.c): return 0 when the address is mapped.  The _dbg write also reaches the ROM (loader, deposit). */
int m63f09_read8 (t_addr pa, uint8 *val);
int m63f09_write8 (t_addr pa, uint8 val);
int m63f09_write8_dbg (t_addr pa, uint8 val);

/* Executes one instruction of a core (m63f09_exec.c): returns 0 and the cycles used, or a STOP_* code (the PC then stays on
   the instruction that stopped). */
int m63f09_step (m63f09_core_t *c, int *cycles);

/* Peripherals on the physical address space (m63f09_cpu.c).  rd/wr return 0 when the register exists.  A device registers its region
   once (a second registration of the same base replaces the first). */
typedef int (*m63f09_io_rd_t) (void *ctx, uint32 off, uint8 *val);
typedef int (*m63f09_io_wr_t) (void *ctx, uint32 off, uint8 val);
void m63f09_io_register (t_addr base, uint32 size, m63f09_io_rd_t rd, m63f09_io_wr_t wr, void *ctx, DEVICE *dev);
/* Debug flag of every device (SET <device> DEBUG=REG) : each read and write of one of its registers, with the core and its PC */
#define M63_DBG_REG     0x0001

/* Core clock in Hz: SET CPU FREQ=n gives the clock for the divider N = 3 of the BAC (default the 100 MHz of the hardware), the BAC
   divides it by N / 3.  The cycles of sim_interval are cycles of this clock. */
extern t_uint64 m63f09_cpu_hz;
extern __thread uint32 m63f09_io_count;                /* accesses that were not to memory (sim_instr : the fast loop stops) */
extern t_uint64 m63f09_cpu_hz_base;

/* BAC 63F81 (m63f09_bac.c): number of cores (SET CPU CORES=n, 1..8), the core that executes, routing of the interrupt lines of the
   devices (m63f09_irq: line numbers of m63f09_set_line), started cores, bus lock. */
extern int m63f09_ncores;
extern __thread int m63f09_cur;                        /* one host thread per core : each has its own */
void m63f09_irq (int line, int level);
int m63f09_bac_started (int k);
void m63f09_bac_lock (const m63f09_core_t *c, int on);
int m63f09_bac_lock_owner (void);
void m63f09_bac_apply_speed (void);                    /* after a change of m63f09_cpu_hz_base */
#define M63_SYSCLK_HZ   24000000ULL                     /* SYSCLK of the peripherals */
/* PS/2 63F20 (m63f09_ps2.c) : SET PS2 CONSOLE sends the keys of the console to the PS/2 keyboard (scan codes of set 2) */
extern int m63f09_ps2_console;
void m63f09_ps2_key (int ch);
/* AMC 63F42 (m63f09_amc.c): windows of the external bus.  m63f09_amc_any : a window is enabled ; m63f09_amc_byte_side : the
   external address goes to the byte side ; m63f09_amc_byte_ptr : the byte of a memory of the byte side (SET AMC EXT8), or NULL ;
   _dbg : also the content of the NOR (loader, DEPOSIT) ; m63f09_amc_byte_rd / _wr : a cycle of the byte side (the NOR answers its
   commands ; nothing there : $FF, the write is lost), always 0. */
extern int m63f09_amc_any;
int m63f09_acia1_ext (void);                       /* LINK_CTRL bit 2 : ACIA1 to its outside port */
int m63f09_amc_byte_side (t_addr pa);
int m63f09_amc_window (t_addr pa);                  /* -1 : no window, 0 : byte side, 1 : 64-bit side */
/* Companion FPGA (m63f09_comp.c), behind the link : m63f09_comp_link is 1 when the device is enabled and LINK_EN is set ; the
   external accesses outside the windows of the AMC then go there (_byte : always succeed).  m63f09_comp_ptr : the byte of the
   companion memory at pa, or NULL.  A block of registers registers its slot : reg is the number of the 8-byte word, hi the half
   (slot 8 only, has_hi) ; the value has the byte of lowest address in its bits 7 to 0. */
extern int m63f09_comp_link;
t_addr m63f09_comp_alias (t_addr pa);                  /* the alias of the SoC without MMU */
void m63f09_comp_ctrl (uint8 link_ctrl);
void m63f09_comp_dbg_rx (uint8 byte, uint32 baud);      /* the debug master 63F99, on the ACIA1 while LINK_CTRL bit 2 = 0 */
int m63f09_comp_dbg_pending (void);
int m63f09_comp_dbg_tx (void);                          /* the next byte of its response, or -1 */
int m63f09_comp_present (void);
uint8 *m63f09_comp_ptr (t_addr pa);
int m63f09_comp_rd (t_addr pa, uint8 *val);
int m63f09_comp_wr (t_addr pa, uint8 val);
typedef struct {
    uint32 (*rd) (int reg, int hi);
    void (*wr) (int reg, int hi, uint32 val);
    void (*reset) (void);
    int has_hi;
} m63f09_comp_slot_t;
void m63f09_comp_slot (int slot, const m63f09_comp_slot_t *ops);
void m63f09_comp_irq (int slot, int level);         /* the bit of the slot in the word of the sources */
/* 63F45 (m63f09_gfx.c) : the byte of the frame memory at offset off of its window */
uint8 *m63f09_gfx_ptr (t_addr off);
void m63f09_gfx_flush (void);                           /* draws the screen as it is, when the simulation stops */
/* 63F45 : the byte off of the EDID of the screen (SET GFX MONITOR), -1 when there is none */
int m63f09_gfx_edid (unsigned off);
/* The masters of the memory of the companion : n bytes at its address a (out of the memory : reads $FF, writes lost) */
int m63f09_pcie_access (t_uint64 pa, uint8 *val, int wr);
void m63f09_ahci_reset (void);                          /* the AHCI card under the PCIe (m63f09_ahci.c) */
void m63f09_ahci_master (int on);
void m63f09_ahci_access (uint32 off, uint8 *val, int wr);
void m63f09_usb_window_key (uint32 key, int up);
void m63f09_usb_window_mouse (int dx, int dy, int buttons);
t_bool m63f09_ps2_window_key (uint32 key, int up);
t_bool m63f09_ps2_window_mouse (int dx, int dy, int buttons);
/* client : the number for the IOMMU (0 : not filtered) */
#define M63F09_IOM_CLIENTS  8
#define M63F09_IOM_SATA(p)  (1 + (p))
#define M63F09_IOM_PQ       5
#define M63F09_IOM_PCIE     6
#define M63F09_IOM_ETH      7
#define M63F09_IOM_USB      8
void m63f09_comp_dma_rd (int client, t_uint64 a, uint8 *buf, uint32 n);
void m63f09_comp_dma_wr (int client, t_uint64 a, const uint8 *buf, uint32 n);
uint8 *m63f09_amc_byte_ptr (t_addr pa);
uint8 *m63f09_amc_byte_ptr_dbg (t_addr pa);
int m63f09_amc_byte_rd (t_addr pa, uint8 *val);
int m63f09_amc_byte_wr (t_addr pa, uint8 val);
/* SLEEP (m63f09_bac.c): m63f09_ptime is the time of the peripherals (sim_gtime without the sleeps of mode 2 and 3) ; m63f09_sleep_idle
   is called by sim_instr when no started core can run, returns 1 while the SoC sleeps (the cores do not run) ; m63f09_sleep_event:
   a wake source that is an event (WK_ACIA0 0x10, WK_ACIA1 0x08, WK_PS2 0x20), returns 1 when the peripherals are frozen. */
double m63f09_ptime (void);
int m63f09_sleep_idle (void);
int m63f09_sleeping (void);
void m63f09_sleep_check (void);
int m63f09_sleep_event (uint16 src);

/* FPU arithmetic (m63f09_fpu.c) */
void m63f09_fpu_exec (int op, int s32, int rm, t_uint64 d1, t_uint64 d2, t_uint64 d3, t_uint64 *res, uint8 *flags);
void m63f09_fpu_cvt (int kind, int cop, int s32, int rm, t_uint64 d1, t_uint64 *res, uint8 *flags);

/* CPU state selected by MD: 6809, 6309, 63F09, 63F09 with FPU (an M63_OPCODE_ARCH_* bit of the generated table) */
uint16 m63f09_arch_of_md (uint8 md);

/* Row of the opcode table for (page, opcode) in the CPU state arch, or NULL (the core takes a TRAP).  The table says which
   assembler target accepts an instruction; the core decodes by its MD register, and the VHDL has one exception: LDMD
   immediate (page 0x11, opcode 0x3D) is decoded in every state, because it is what leaves the 6809 state. */
const m63f09_op_t *m63f09_find_op (uint8 page, uint8 opcode, uint16 arch);

/* Disassembler (m63f09_dis.c): prints one instruction from the bytes mem[0..avail-1] found at logical address addr and
   returns its length in bytes (1 for an unknown opcode, shown as .byte).  wide = 1 in 32-bit mode (wider fields). */
int m63f09_disasm (FILE *of, t_addr addr, const uint8 *mem, int avail, uint16 arch, int wide);
#define M63_MAXINSN     12                              /* longest instruction (page + opcode + 64-bit immediate = 10) */

#endif

/* MMU 63F29 (m63f09_mmu.c).  m63f09_mmu_active: 0 while the MMU and its FUSE have never been touched (translation is then the plain
   0xF prefix), so the interpreter keeps its fast path.  Kinds of access: */
#define MMU_FETCH_OP    0                               /* first byte of an instruction: needs execute and read */
#define MMU_FETCH       1                               /* other bytes of the instruction: read */
#define MMU_READ        2
#define MMU_WRITE       3
#define MMU_VECTOR      4                               /* interrupt vector: ring 0 */
int m63f09_mmu_active (const m63f09_core_t *c);
int m63f09_mmu_user (const m63f09_core_t *c);             /* MMU enabled and ring not 0: privileged operations */
int m63f09_mmu_user_data (const m63f09_core_t *c);
int m63f09_mmu_fuse_active (const m63f09_core_t *c);    /* FUSE is not 0: the interrupt lines are masked */
void m63f09_mmu_set_total (const m63f09_core_t *c, uint32 total);
void m63f09_mmu_advance (const m63f09_core_t *c, int cycles);
int m63f09_mmu_xlate (const m63f09_core_t *c, uint32 la, int kind, uint32 pos, t_uint64 *pa);   /* 0, or 1 for a page fault */
int m63f09_mmu_pf_level (const m63f09_core_t *c);
void m63f09_mmu_pf_begin (const m63f09_core_t *c);
void m63f09_mmu_pf_done (const m63f09_core_t *c);
void m63f09_mmu_pf_insn (const m63f09_core_t *c);                                  /* an instruction starts */
int m63f09_mmu_peek (const m63f09_core_t *c, uint32 la, t_uint64 *pa);         /* for the debugger: no side effect ; 1 if not mapped */
/* m63f09_cpu.c : the bytes at logical address la for core c, through its MMU and its state (16-bit : $FFFF:la), no side effect ;
   returns how many could be read (it stops at the first that cannot) */
int m63f09_peek_bytes (const m63f09_core_t *c, uint32 la, uint8 *buf, int n);
int m63f09_poke_bytes (const m63f09_core_t *c, uint32 la, const uint8 *buf, int n);
extern int m63f09_step_core;                            /* gdb : stop after one instruction of this core (-1 : none) */
extern uint32 m63f09_elf_flags;                         /* e_flags of the last ELF loaded (bit 0 : 32-bit, bit 1 : FPU) */
extern int m63f09_elf_loaded;
extern CTAB m63f09_cmds[];
void m63f09_view_sync (void);                         /* the registers shown by the CPU device (SET CPU VIEW) take those of the core */                              /* commands of this simulator (m63f09_gdb.c : GDB) */
/* Cycles a device adds to the instruction being executed (the context engine holds the core during a command) */
extern __thread int32 m63f09_stall;
extern __thread int m63f09_why;                        /* line of the last refusal of m63f09_exec.c */
/* One host thread per core (m63f09_mt.c, SET CPU THREADS ; design : THREADS.md) */
extern int m63f09_mt_active;                           /* a run with several threads is in progress */
extern __thread int m63f09_mt_held;                    /* this thread holds the monitor */
t_stat m63f09_mt_run (t_uint64 *sys_now, t_uint64 *icount);
void m63f09_mt_set_line (m63f09_core_t *c, int line, int level);
void m63f09_mt_reset (void);
int m63f09_mt_io_begin (t_addr pa, int wr);
void m63f09_mt_io_end (int how);
void m63f09_mt_bus_begin (int k);
void m63f09_mt_bus_end (int k, int held);
void m63f09_mt_excl (int on);
void m63f09_exec_init (void);                          /* m63f09_exec.c : the decoding tables */
void m63f09_comp_prepare (void);                       /* m63f09_comp.c : the memories, before the threads */
uint8 *m63f09_host_ptr (t_addr pa, int wr);            /* m63f09_cpu.c : the byte of a memory at pa, or NULL */
/* Interleaving of the cores (m63f09_co.c, SET CPU INTERLEAVE) : 0 between instructions, 1 between the bus accesses by the time of
   each core, 2 between the bus accesses at random (seeded) */
extern int m63f09_interleave;
extern int m63f09_co_drain;
extern int m63f09_co_alone;
int m63f09_co_run (int id, m63f09_core_t *c, int *r, int *cycles);
void m63f09_co_yield (uint32 pos);
int m63f09_co_busy (int id);
uint32 m63f09_co_pos (int id);
/* DMA 63F44, context channel (m63f09_dma.c) */
int m63f09_dma_ctx (int to_mem, t_uint64 addr, uint8 *img, int len);

