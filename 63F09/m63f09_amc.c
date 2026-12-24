/* m63f09_amc.c: control page of the AMC 63F42 of the 63F09 SoC (windows of the external bus, LINK_STATUS, LINK_CTRL)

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

   Source: 63F42.vhd (control page, decoding of the windows) and the chapter "L'architecture générale" of the manual (section of the
   bridge to the external bus).  Page at $FFFE1000 (4 KB, the registers repeat every 64 bytes : A(5:0) is decoded):
     +8n+0..2  BASE of window n (n = 0..3) : A35-A12 on 24 bits, +0 = A35-A28
     +8n+3..5  MASK of window n : a 1 = an address bit compared
     +8n+6     ATTR of window n : 7 EN, 6 reserved (0), 5 W64, 4-0 ATT (wait, in cycles of 12 ticks)
     +$20      LINK_STATUS (read) : 0 READY, 1 LINKUP ; 0 without the companion (SET COMP ENABLE, m63f09_comp.c)
     +$21      LINK_CTRL : 0 LINK_EN (stays 0 without the companion), 1 RST_n of the companion (1 = released), 2 the ACIA1 to
               its outside port (0 = to the companion, the value after the reset ; m63f09_acia.c)
   BASE and MASK are written in shadow copies ; the write of ATTR makes the two copies effective with the attribute.  A read gives
   the effective values.  Everything is 0 after the reset : no window.
   An access of the external domain (below the internal pages $F-FFFC to $F-FFFF) goes to the first window (lowest number) with
   EN = 1 and ((A35..A12 xor BASE) and MASK) = 0 : the byte side for W64 = 0, the 64-bit side for W64 = 1 ; outside every window to
   the link if LINK_EN, else to the 64-bit side (SET CPU EXTMEM).  The byte side holds the memories of SET AMC EXT8=BASE:SIZE
   (hexadecimal, like --ext8 of soc63f09, initialised to 0) ; an address of the byte side that no memory answers reads $FF and a write
   there is lost, as on soc63f09 (no bus error, for the cores as for the DMA).
   The NOR flash of the byte side (one, SET AMC NOR=BASE:SIZE, SIZE a multiple of 128 KiB ; NORFILE=path, NORPROG=us, NORERASE=us),
   the model of soc63f09 (emulator src/soc/nor.c, option --nor) : x8, AMD/Spansion commands with CFI, uniform sectors of 128 KiB.
   Reset F0 (except as the data of a program), CFI query 98 at AA, autoselect AA/55/90 (manufacturer $01 at 0, device $7E at 2),
   byte program AA/55/A0 then address/data (only clears bits), sector erase AA/55/80/AA/55 then sector/30, chip erase .../10 at AAA ;
   unlock addresses AAA and 555 (x8, the low 12 bits).  During an operation (NORPROG, 60 us, and NORERASE, 1000 us, by default : the
   real ones are far too long to simulate) a read gives the status DQ7 = complement of bit 7 of the data programmed (0 during an
   erase), DQ6 toggling at each read, DQ3 = 1 during an erase ; writes are ignored.  NORFILE : read at once (erased : $FF), written
   back after each program or erase.  NORCHIPS=2 (the board) : SIZE is two chips, one after the other, each with its own commands,
   CFI and operations ; 1 by default.  The time is the time of the system (the flash is outside the SoC).
   Not modelled: the wait ATT and the cycles of the bus (timing), B8.
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"

extern DEVICE amc_dev;

#define NWIN        4
#define NEXT8       4
#define AMC_BASE    0xFFFFE1000ULL

static struct {
    uint32 base[NWIN], mask[NWIN];                      /* effective : 24 bits, A35-A12 */
    uint32 sbase[NWIN], smask[NWIN];                    /* shadow copies */
    uint8  attr[NWIN];
    uint8  link_ctrl;                                   /* bit 2 ACIA1 outside, bit 1 RST_n ; bit 0 LINK_EN (companion only) */
} amc;

static struct {
    t_addr base;
    t_uint64 size;
    uint8 *mem;
} ext8[NEXT8];

/* The NOR */
#define NOR_SECTOR  0x20000u
enum { M_READ, M_U1, M_U2, M_PROG, M_E1, M_E2, M_E3, M_AUTO, M_CFI };

static struct {
    t_addr base;
    t_uint64 size;
    uint8 *mem;
    uint32 chips;                                       /* 1 or 2 chips of size / chips bytes, one after the other */
    struct norchip {                                    /* each one has its own commands and operations */
        int mode;
        int busy_kind;                                  /* 0 none, 1 program, 2 erase */
        double busy_until;                              /* sim_gtime */
        uint8 busy_data;
        int toggle;
    } chip[2];
    uint32 prog_us, erase_us;
    char path[CBUFSIZE];
    uint32 programs, erases, bad_cmds;
} nor = { 0, 0, NULL, 1, { { M_READ, 0, 0, 0, 0 }, { M_READ, 0, 0, 0, 0 } }, 60, 1000 };

#define NOR_CHIP    (nor.size / nor.chips)

int m63f09_amc_any = 0;                                 /* a window is enabled : the external accesses are decoded */

static void amc_recount (void)
{
    int n;

    m63f09_amc_any = 0;
    for (n = 0; n < NWIN; n++)
        if (amc.attr[n] & 0x80)
            m63f09_amc_any = 1;
}

/* 1 when the external address pa goes to the byte side (called only when m63f09_amc_any) */
int m63f09_amc_byte_side (t_addr pa)
{
    uint32 hi = (uint32) ((pa >> 12) & 0xFFFFFF);
    int n;

    for (n = 0; n < NWIN; n++)
        if ((amc.attr[n] & 0x80) && ((hi ^ amc.base[n]) & amc.mask[n]) == 0)
            return !(amc.attr[n] & 0x20);
    return 0;
}

int m63f09_amc_window (t_addr pa)
{
    uint32 hi = (uint32) ((pa >> 12) & 0xFFFFFF);
    int n;

    for (n = 0; n < NWIN; n++)
        if ((amc.attr[n] & 0x80) && ((hi ^ amc.base[n]) & amc.mask[n]) == 0)
            return (amc.attr[n] & 0x20) != 0;
    return -1;
}

/* The byte of a memory of the byte side at pa, or NULL */
uint8 *m63f09_amc_byte_ptr (t_addr pa)
{
    int i;

    for (i = 0; i < NEXT8; i++)
        if (ext8[i].mem && pa >= ext8[i].base && pa - ext8[i].base < ext8[i].size)
            return &ext8[i].mem[pa - ext8[i].base];
    return NULL;
}

uint8 *m63f09_amc_byte_ptr_dbg (t_addr pa)
{
    uint8 *p = m63f09_amc_byte_ptr (pa);

    if (!p && nor.mem && pa >= nor.base && pa - nor.base < nor.size)
        p = &nor.mem[pa - nor.base];
    return p;
}

/* writes back the bytes changed ; the whole file only when it is not there yet or has another size */
static void nor_save (t_uint64 off, t_uint64 len)
{
    FILE *f;

    if (!nor.path[0])
        return;
    f = fopen (nor.path, "r+b");
    if (f && (fseek (f, 0, SEEK_END) || (t_uint64) ftell (f) != nor.size)) {
        fclose (f);
        f = NULL;
    }
    if (!f) {
        f = fopen (nor.path, "wb");
        off = 0;
        len = nor.size;
    }
    if (f) {
        if (!fseek (f, (long) off, SEEK_SET))
            fwrite (nor.mem + off, 1, (size_t) len, f);
        fclose (f);
    }
}

static int log2u (t_uint64 v)
{
    int r = 0;

    while (v > 1) {
        v >>= 1;
        r++;
    }
    return r;
}

/* CFI query, x8 : the byte address is twice the word address of the table, the odd bytes read 0 */
static uint8 nor_cfi (t_uint64 off)
{
    t_uint64 w = off >> 1, nsect = NOR_CHIP / NOR_SECTOR;

    if (off & 1)
        return 0;
    switch (w) {
    case 0x10: return 'Q';
    case 0x11: return 'R';
    case 0x12: return 'Y';
    case 0x13: return 0x02;                             /* AMD/Spansion command set */
    case 0x1F: return 6;                                /* typical byte program : 2^6 us */
    case 0x21: return 9;                                /* typical sector erase : 2^9 ms */
    case 0x23: return 3;
    case 0x25: return 3;
    case 0x27: return (uint8) log2u (NOR_CHIP);
    case 0x28: return 0x02;                             /* x8 / x16 */
    case 0x2C: return 1;                                /* one region of erase blocks */
    case 0x2D: return (uint8) ((nsect - 1) & 0xFF);
    case 0x2E: return (uint8) ((nsect - 1) >> 8);
    case 0x2F: return (uint8) ((NOR_SECTOR / 256) & 0xFF);
    case 0x30: return (uint8) ((NOR_SECTOR / 256) >> 8);
    default: return 0;
    }
}

static int nor_busy (struct norchip *c)
{
    if (c->busy_kind && sim_gtime () >= c->busy_until)
        c->busy_kind = 0;
    return c->busy_kind != 0;
}

static uint8 nor_read (t_uint64 off)
{
    struct norchip *c = &nor.chip[off / NOR_CHIP];
    uint8 s;

    if (nor_busy (c)) {
        s = (uint8) (c->toggle ? 0x40 : 0x00);
        s |= c->busy_kind == 1 ? (uint8) (~c->busy_data & 0x80) : 0x08;
        c->toggle ^= 1;                                 /* DQ6 toggles at the end of each read cycle */
        return s;
    }
    switch (c->mode) {
    case M_AUTO:
        return (off & 0xFF) == 0 ? 0x01 : ((off & 0xFF) == 2 ? 0x7E : 0x00);
    case M_CFI:
        return nor_cfi (off & 0xFF);
    default:
        return nor.mem[off];
    }
}

static void nor_start (struct norchip *c, int kind, uint32 us)
{
    c->busy_kind = kind;
    c->busy_until = sim_gtime () + (double) us * (double) m63f09_cpu_hz / 1.0e6;
    c->toggle = 0;
}

static void nor_write (t_uint64 off, uint8 v)
{
    t_uint64 a = off & 0xFFF, first = off - off % NOR_CHIP;
    struct norchip *c = &nor.chip[off / NOR_CHIP];

    if (nor_busy (c))
        return;
    if (v == 0xF0 && c->mode != M_PROG) {              /* reset, except as the data of a program */
        c->mode = M_READ;
        return;
    }
    switch (c->mode) {
    case M_READ:
    case M_AUTO:
        if (v == 0x98 && (off & 0xFF) == 0xAA)
            c->mode = M_CFI;
        else if (c->mode == M_READ && v == 0xAA && a == 0xAAA)
            c->mode = M_U1;
        else
            nor.bad_cmds++;
        break;
    case M_CFI:
        break;
    case M_U1:
        c->mode = (v == 0x55 && a == 0x555) ? M_U2 : M_READ;
        break;
    case M_U2:
        c->mode = M_READ;
        if (a != 0xAAA)
            nor.bad_cmds++;
        else if (v == 0xA0)
            c->mode = M_PROG;
        else if (v == 0x80)
            c->mode = M_E1;
        else if (v == 0x90)
            c->mode = M_AUTO;
        else
            nor.bad_cmds++;
        break;
    case M_PROG:
        nor.mem[off] &= v;
        c->busy_data = v;
        nor_start (c, 1, nor.prog_us);
        nor.programs++;
        c->mode = M_READ;
        nor_save (off, 1);
        break;
    case M_E1:
        c->mode = (v == 0xAA && a == 0xAAA) ? M_E2 : M_READ;
        break;
    case M_E2:
        c->mode = (v == 0x55 && a == 0x555) ? M_E3 : M_READ;
        break;
    case M_E3:
        c->mode = M_READ;
        if (v == 0x30)
            memset (nor.mem + (off & ~(t_uint64) (NOR_SECTOR - 1)), 0xFF, NOR_SECTOR);
        else if (v == 0x10 && a == 0xAAA)
            memset (nor.mem + first, 0xFF, (size_t) NOR_CHIP);
        else {
            nor.bad_cmds++;
            break;
        }
        nor_start (c, 2, nor.erase_us);
        nor.erases++;
        if (v == 0x30)
            nor_save (off & ~(t_uint64) (NOR_SECTOR - 1), NOR_SECTOR);
        else
            nor_save (first, NOR_CHIP);
        break;
    default:
        c->mode = M_READ;
        break;
    }
}

int m63f09_amc_byte_rd (t_addr pa, uint8 *val)
{
    uint8 *p = m63f09_amc_byte_ptr (pa);

    if (p)
        *val = *p;
    else if (nor.mem && pa >= nor.base && pa - nor.base < nor.size)
        *val = nor_read (pa - nor.base);
    else
        *val = 0xFF;
    return 0;
}

int m63f09_amc_byte_wr (t_addr pa, uint8 val)
{
    uint8 *p = m63f09_amc_byte_ptr (pa);

    if (p)
        *p = val;
    else if (nor.mem && pa >= nor.base && pa - nor.base < nor.size)
        nor_write (pa - nor.base, val);
    return 0;
}

static int amc_rd (void *ctx, uint32 off, uint8 *val)
{
    int n, k;

    off &= 0x3F;
    n = (int) (off >> 3);
    k = (int) (off & 7);
    *val = 0;
    if (!(off & 0x20) && n < NWIN) {
        switch (k) {
        case 0: case 1: case 2:
            *val = (uint8) (amc.base[n] >> (16 - 8 * k));
            break;
        case 3: case 4: case 5:
            *val = (uint8) (amc.mask[n] >> (16 - 8 * (k - 3)));
            break;
        case 6:
            *val = amc.attr[n];
            break;
        default:
            break;
        }
    } else if (off == 0x21)
        *val = amc.link_ctrl;
    else if (off == 0x20 && m63f09_comp_present () && (amc.link_ctrl & 2))
        *val = 0x03;                                    /* LINK_STATUS : READY, LINKUP */
    return 0;                                           /* the reserved bytes read 0 */
}

static int amc_wr (void *ctx, uint32 off, uint8 val)
{
    int n, k;

    off &= 0x3F;
    n = (int) (off >> 3);
    k = (int) (off & 7);
    if (!(off & 0x20) && n < NWIN) {
        switch (k) {
        case 0: case 1: case 2:
            amc.sbase[n] = (amc.sbase[n] & ~(0xFFu << (16 - 8 * k))) | ((uint32) val << (16 - 8 * k));
            break;
        case 3: case 4: case 5:
            amc.smask[n] = (amc.smask[n] & ~(0xFFu << (16 - 8 * (k - 3)))) | ((uint32) val << (16 - 8 * (k - 3)));
            break;
        case 6:
            amc.base[n] = amc.sbase[n];
            amc.mask[n] = amc.smask[n];
            amc.attr[n] = (uint8) (val & 0xBF);
            amc_recount ();
            break;
        default:
            break;
        }
    } else if (off == 0x21) {
        /* without companion there is no link controller : LINK_EN stays 0 */
        amc.link_ctrl = (uint8) (val & (m63f09_comp_present () ? 0x07 : 0x06));
        m63f09_comp_ctrl (amc.link_ctrl);
    }
    return 0;
}

/* LINK_CTRL bit 2 : the ACIA1 goes to its outside port (1) or to the companion (0) */
int m63f09_acia1_ext (void)
{
    return (amc.link_ctrl >> 2) & 1;
}

static t_stat amc_reset (DEVICE *dptr)
{
    memset (&amc, 0, sizeof (amc));
    amc_recount ();
    m63f09_comp_ctrl (0);
    m63f09_io_register (AMC_BASE, 0x1000, amc_rd, amc_wr, NULL, &amc_dev);
    return SCPE_OK;
}

static t_stat amc_set_ext8 (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    char gbuf[CBUFSIZE], *colon;
    t_uint64 base, size;
    int i;

    if (val) {                                          /* NOEXT8 */
        for (i = 0; i < NEXT8; i++) {
            free (ext8[i].mem);
            ext8[i].mem = NULL;
        }
        return SCPE_OK;
    }
    if (!cptr || !*cptr)
        return SCPE_ARG;
    strlcpy (gbuf, cptr, sizeof (gbuf));
    colon = strchr (gbuf, ':');
    if (!colon)
        return SCPE_ARG;
    *colon = 0;
    base = strtoull (gbuf, NULL, 16);
    size = strtoull (colon + 1, NULL, 16);
    if (size == 0 || size > 0x10000000ULL || base + size > PA_RAM_BASE)
        return SCPE_ARG;
    for (i = 0; i < NEXT8 && ext8[i].mem; i++)
        ;
    if (i == NEXT8)
        return SCPE_NXM;
    ext8[i].mem = (uint8 *) calloc ((size_t) size, 1);
    if (!ext8[i].mem)
        return SCPE_MEM;
    ext8[i].base = (t_addr) base;
    ext8[i].size = size;
    return SCPE_OK;
}

static t_stat nor_load (void)
{
    FILE *f;

    memset (nor.mem, 0xFF, (size_t) nor.size);
    if (!nor.path[0])
        return SCPE_OK;
    f = fopen (nor.path, "rb");
    if (!f)
        return SCPE_OK;                                 /* a new file : the flash is erased */
    if (fread (nor.mem, 1, (size_t) nor.size, f) == 0 && ferror (f)) {
        fclose (f);
        return SCPE_IOERR;
    }
    fclose (f);
    return SCPE_OK;
}

/* SET AMC NOR=BASE:SIZE (val 0), NONOR (1), NORFILE=path (2), NORPROG=us (3), NORERASE=us (4), NORCHIPS=1|2 (5) */
static t_stat amc_set_nor (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    char gbuf[CBUFSIZE], *colon;
    t_uint64 base, size;
    t_value v;
    t_stat r;

    switch (val) {
    case 0:
        if (!cptr || !*cptr)
            return SCPE_ARG;
        strlcpy (gbuf, cptr, sizeof (gbuf));
        colon = strchr (gbuf, ':');
        if (!colon)
            return SCPE_ARG;
        *colon = 0;
        base = strtoull (gbuf, NULL, 16);
        size = strtoull (colon + 1, NULL, 16);
        if (size == 0 || size % NOR_SECTOR || size > 0x10000000ULL || base + size > PA_RAM_BASE)
            return SCPE_ARG;
        free (nor.mem);
        nor.mem = (uint8 *) malloc ((size_t) size);
        if (!nor.mem)
            return SCPE_MEM;
        nor.base = (t_addr) base;
        nor.size = size;
        memset (nor.chip, 0, sizeof (nor.chip));       /* M_READ, idle */
        return nor_load ();
    case 1:
        free (nor.mem);
        nor.mem = NULL;
        return SCPE_OK;
    case 5:                                             /* NORCHIPS */
        if (!cptr)
            return SCPE_ARG;
        v = get_uint (cptr, 10, 2, &r);
        if (r != SCPE_OK || v == 0)
            return SCPE_ARG;
        nor.chips = (uint32) v;
        memset (nor.chip, 0, sizeof (nor.chip));
        return SCPE_OK;
    case 2:
        if (!cptr || !*cptr)
            return SCPE_ARG;
        strlcpy (nor.path, cptr, sizeof (nor.path));
        return nor.mem ? nor_load () : SCPE_OK;
    default:
        if (!cptr)
            return SCPE_ARG;
        v = get_uint (cptr, 10, 100000000, &r);
        if (r != SCPE_OK)
            return r;
        if (val == 3)
            nor.prog_us = (uint32) v;
        else
            nor.erase_us = (uint32) v;
        return SCPE_OK;
    }
}

static t_stat amc_show_nor (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    if (!nor.mem)
        fprintf (st, "no NOR");
    else
        fprintf (st, "NOR %09llX:%llX, program %u us, erase %u us%s%s, %u programs, %u erases, %u bad commands",
                 (unsigned long long) nor.base, (unsigned long long) nor.size, nor.prog_us, nor.erase_us,
                 nor.path[0] ? ", file " : "", nor.path, nor.programs, nor.erases, nor.bad_cmds);
    fputc ('\n', st);
    return SCPE_OK;
}

static t_stat amc_show_ext8 (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    int i, n = 0;

    for (i = 0; i < NEXT8; i++)
        if (ext8[i].mem) {
            fprintf (st, "%sbyte side %09llX:%llX", n ? ", " : "", (unsigned long long) ext8[i].base,
                     (unsigned long long) ext8[i].size);
            n++;
        }
    if (!n)
        fprintf (st, "no memory on the byte side");
    fputc ('\n', st);
    return SCPE_OK;
}

UNIT amc_unit = { UDATA (NULL, 0, 0) };

REG amc_reg[] = {
    { BRDATAD (BASE, amc.base, 16, 24, NWIN, "effective BASE of the windows (A35-A12)") },
    { BRDATAD (MASK, amc.mask, 16, 24, NWIN, "effective MASK of the windows") },
    { BRDATAD (ATTR, amc.attr, 16, 8, NWIN, "ATTR of the windows : 7 EN, 5 W64, 4-0 ATT") },
    { HRDATAD (LINKCTRL, amc.link_ctrl, 8, "LINK_CTRL : 2 ACIA1 to the outside port, 1 RST_n of the companion") },
    { NULL }
};

MTAB amc_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "EXT8", "EXT8=BASE:SIZE", &amc_set_ext8, &amc_show_ext8, NULL,
      "A memory on the byte side of the external bus (hexadecimal physical address and size, initialised to 0)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, NULL, "NOEXT8", &amc_set_ext8, NULL, NULL, "Remove the memories of the byte side" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_SHP, 0, "NOR", "NOR=BASE:SIZE", &amc_set_nor, &amc_show_nor, NULL,
      "The NOR flash of the byte side (hexadecimal ; SIZE a multiple of 128 KiB), erased or read from NORFILE" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 1, NULL, "NONOR", &amc_set_nor, NULL, NULL, "Remove the NOR" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_NC, 2, NULL, "NORFILE", &amc_set_nor, NULL, NULL,
      "NORFILE=path : the content of the NOR, read now and written back after each program or erase" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 3, NULL, "NORPROG", &amc_set_nor, NULL, NULL, "NORPROG=us : time of a byte program (60)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 4, NULL, "NORERASE", &amc_set_nor, NULL, NULL, "NORERASE=us : time of an erase (1000)" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 5, NULL, "NORCHIPS", &amc_set_nor, NULL, NULL, "NORCHIPS=1|2 : chips in the window (1)" },
    { 0 }
};

DEVICE amc_dev = {
    "AMC", &amc_unit, amc_reg, amc_mod,
    1, 16, 8, 1, 16, 8,
    NULL, NULL, &amc_reset, NULL, NULL, NULL,
    NULL, 0, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL
};
