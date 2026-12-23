/* m63f09_comp.c: companion FPGA of the 63F09 SoC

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

   Source: the companion design (FABRIC_SoCcp 74F151.vhd, SoCcp.vhd, COMPAGNON.md).  The companion is an FPGA behind the link of
   the AMC : SET COMP ENABLE makes it present (it is disabled by default : the SoC without companion), LINK_CTRL of the AMC
   releases it from reset (RST_n) and routes the external accesses to it (LINK_EN), LINK_STATUS then reads READY and LINKUP.
   Its 36-bit address space :
     $E:0000:0000 - $E:0007:FFFF   16 slots of 32 KB of registers, 32 bits, register r at the byte 8r (the bytes 4 to 7 read 0).
                                   The register is written when the byte of highest address arrives after the three others (the
                                   processor does one access per byte) ; one word at a time per slot.  An absent block reads
                                   $FFFFFFFF.  Slot 15 : the map (identification, size of the memory, accesses out of the memory,
                                   interrupt sources)
     below SET COMP MEM=n (MB)     the DDR4 of the companion
     elsewhere                     null target : reads $FF, writes dropped, counted in slot 15
   The interrupt of the companion (ALERT_n) is ORed with the IRQ pin of the SoC.
   The graphics controller and its window at $D:0000:0000 : m63f09_gfx.c.
   Not modelled : the time of the link, the PCIe windows (the block is not modelled yet), the caches.
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"

#define COMP_REG_BASE   0xE00000000ULL
#define COMP_REG_END    0xE00080000ULL
#define COMP_ID         0x63F71001u
#define NSLOT           16
#define GFX_BASE        0xD00000000ULL                  /* window of the frame memory of the 63F45 */
#define GFX_END         0xD02000000ULL

extern DEVICE comp_dev;

int m63f09_comp_link = 0;

static uint8 *comp_mem = NULL;
static uint32 comp_mb = 256;                            /* SET COMP MEM=n ; the memory is allocated at the first use */
static void comp_hw_reset (void);
static uint8 comp_ctrl = 0;                             /* LINK_CTRL of the AMC */
static const m63f09_comp_slot_t *comp_slot[NSLOT];

static struct {
    uint32 data[NSLOT];                                 /* the register being written, byte by byte */
    uint8 have[NSLOT];
    uint16 tag[NSLOT];                                  /* register number and half */
    uint8 oor;                                          /* an access out of the memory has been made */
    t_uint64 oor_addr;
    uint32 oor_count;
    uint8 irq;                                          /* the levels of the interrupt sources */
} comp;

int m63f09_comp_present (void)
{
    return !(comp_dev.flags & DEV_DIS);
}

static void comp_hw_reset (void)
{
    int n;

    memset (&comp, 0, sizeof (comp));
    for (n = 0; n < NSLOT; n++)
        if (comp_slot[n] && comp_slot[n]->reset)
            comp_slot[n]->reset ();
    m63f09_irq (M63_LINE_IRQ, 0);
}

/* LINK_CTRL of the AMC has been written (or reset) */
void m63f09_comp_ctrl (uint8 link_ctrl)
{
    if (m63f09_comp_present () && (comp_ctrl & 2) && !(link_ctrl & 2))
        comp_hw_reset ();
    comp_ctrl = link_ctrl;
    m63f09_comp_link = m63f09_comp_present () && (link_ctrl & 1);
}

void m63f09_comp_slot (int slot, const m63f09_comp_slot_t *ops)
{
    comp_slot[slot] = ops;
}

void m63f09_comp_irq (int source, int level)
{
    if (level)
        comp.irq |= (uint8) (1 << source);
    else
        comp.irq &= (uint8) ~(1 << source);
    m63f09_irq (M63_LINE_IRQ, comp.irq != 0);
}

/* Slot 15 : the map */
static uint32 map_rd (int reg, int hi)
{
    switch (reg & 7) {
    case 0: return COMP_ID;
    case 1: return comp_mb;
    case 2: return comp.oor;
    case 3: return (uint32) comp.oor_addr;
    case 4: return (uint32) (comp.oor_addr >> 32) & 0xF;
    case 5: return comp.oor_count;
    case 6: return comp.irq;
    default: return 0xFFFFFFFF;
    }
}

static void map_wr (int reg, int hi, uint32 val)
{
    if ((reg & 7) == 2 && (val & 1)) {
        comp.oor = 0;
        comp.oor_count = 0;
    }
}

static const m63f09_comp_slot_t map_slot = { map_rd, map_wr, NULL, 0 };

/* Slot 7 : the reconfiguration of the FPGA (63F73, ICAP.md).  The key restarts the companion from an image of the flash : its
   registers and its memory are lost (the simulator has one image, the address is only kept in the message). */
#define ICAP_ID         0x63F73001u
#define ICAP_KEY        0xA5C3F00Du

static struct {
    uint32 boot_addr, bad_key;
} icap;

static uint32 icap_rd (int reg, int hi)
{
    switch (reg) {
    case 0: return ICAP_ID;
    case 1: return icap.boot_addr;
    case 2: return 0;
    case 3: return icap.bad_key << 2;
    default: return 0;
    }
}

static void icap_wr (int reg, int hi, uint32 val)
{
    if (reg == 1)
        icap.boot_addr = val;
    else if (reg == 3 && (val & 4))
        icap.bad_key = 0;
    else if (reg == 2 && val != ICAP_KEY)
        icap.bad_key = 1;
    else if (reg == 2) {
        sim_printf ("COMP: the FPGA restarts from the image at %08X of its flash\n", icap.boot_addr);
        free (comp_mem);
        comp_mem = NULL;
        comp_hw_reset ();
    }
}

static void icap_reset (void)
{
    memset (&icap, 0, sizeof (icap));
}

static const m63f09_comp_slot_t icap_slot = { icap_rd, icap_wr, icap_reset, 0 };

uint8 *m63f09_comp_ptr (t_addr pa)
{
    if (!(comp_ctrl & 2))
        return NULL;
    if (pa >= GFX_BASE && pa < GFX_END)
        return m63f09_gfx_ptr (pa - GFX_BASE);
    if ((pa >= COMP_REG_BASE && pa < COMP_REG_END) || pa >= ((t_addr) comp_mb << 20))
        return NULL;
    if (!comp_mem)
        comp_mem = (uint8 *) calloc ((size_t) comp_mb << 20, 1);
    return comp_mem ? comp_mem + pa : NULL;
}

static void comp_oor (t_addr pa)
{
    if (!comp.oor) {
        comp.oor = 1;
        comp.oor_addr = pa & ~(t_uint64) 7;
    }
    if (comp.oor_count != 0xFFFFFFFF)
        comp.oor_count++;
}

static uint8 *dma_ptr (t_uint64 a)
{
    if (a >= ((t_uint64) comp_mb << 20))
        return NULL;
    if (!comp_mem)
        comp_mem = (uint8 *) calloc ((size_t) comp_mb << 20, 1);
    return comp_mem ? comp_mem + a : NULL;
}

void m63f09_comp_dma_rd (t_uint64 a, uint8 *buf, uint32 n)
{
    uint32 i;

    for (i = 0; i < n; i++) {
        uint8 *p = dma_ptr ((a + i) & PA_MASK);

        if (p)
            buf[i] = *p;
        else {
            buf[i] = 0xFF;
            comp_oor ((a + i) & PA_MASK);
        }
    }
}

void m63f09_comp_dma_wr (t_uint64 a, const uint8 *buf, uint32 n)
{
    uint32 i;

    for (i = 0; i < n; i++) {
        uint8 *p = dma_ptr ((a + i) & PA_MASK);

        if (p)
            *p = buf[i];
        else
            comp_oor ((a + i) & PA_MASK);
    }
}

/* The accesses that are not to the memory */
int m63f09_comp_rd (t_addr pa, uint8 *val)
{
    const m63f09_comp_slot_t *s;
    int slot, reg, hi;
    uint32 v = 0xFFFFFFFF;

    *val = 0xFF;
    if (!(comp_ctrl & 2))                               /* held in reset : nothing answers */
        return 0;
    if (m63f09_pcie_access (pa, val, 0))                /* a window of the PCIe, over the memory */
        return 0;
    if (pa < COMP_REG_BASE || pa >= COMP_REG_END) {
        comp_oor (pa);
        return 0;
    }
    slot = (int) ((pa - COMP_REG_BASE) >> 15);
    reg = (int) ((pa >> 3) & 63);
    hi = (int) ((pa >> 2) & 1);
    s = comp_slot[slot];
    if (hi && !(s && s->has_hi))
        v = 0;
    else if (s)
        v = s->rd (reg, hi);
    *val = (uint8) (v >> (8 * (pa & 3)));
    return 0;
}

int m63f09_comp_wr (t_addr pa, uint8 val)
{
    const m63f09_comp_slot_t *s;
    int slot, lane, hi;
    uint16 tag;

    if (!(comp_ctrl & 2))
        return 0;
    if (m63f09_pcie_access (pa, &val, 1))
        return 0;
    if (pa < COMP_REG_BASE || pa >= COMP_REG_END) {
        comp_oor (pa);
        return 0;
    }
    slot = (int) ((pa - COMP_REG_BASE) >> 15);
    lane = (int) (pa & 3);
    hi = (int) ((pa >> 2) & 1);
    tag = (uint16) (((pa >> 3) & 63) << 1 | hi);
    if (lane == 0 || comp.tag[slot] != tag)             /* a new word */
        comp.have[slot] = 0;
    comp.tag[slot] = tag;
    comp.data[slot] = (comp.data[slot] & ~(0xFFu << (8 * lane))) | ((uint32) val << (8 * lane));
    comp.have[slot] |= (uint8) (1 << lane);
    if (lane == 3 && comp.have[slot] == 0xF) {
        comp.have[slot] = 0;
        s = comp_slot[slot];
        if (s && s->wr && (!hi || s->has_hi))
            s->wr (tag >> 1, hi, comp.data[slot]);
    }
    return 0;
}

static t_stat comp_reset (DEVICE *dptr)
{
    m63f09_comp_slot (7, &icap_slot);
    m63f09_comp_slot (15, &map_slot);
    comp_hw_reset ();
    m63f09_comp_ctrl (0);                               /* the AMC is reset too : LINK_CTRL is 0 */
    return SCPE_OK;
}

static t_stat comp_set_mem (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    t_stat r;
    t_value mb;

    if (!cptr)
        return SCPE_ARG;
    mb = get_uint (cptr, 10, 4096, &r);
    if (r != SCPE_OK || mb == 0)
        return SCPE_ARG;
    free (comp_mem);
    comp_mem = NULL;
    comp_mb = (uint32) mb;
    return SCPE_OK;
}

static t_stat comp_show_mem (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "memory %u MB", comp_mb);
    return SCPE_OK;
}

static UNIT comp_unit = { UDATA (NULL, 0, 0) };

static REG comp_reg[] = {
    { HRDATAD (LINKCTRL, comp_ctrl, 8, "LINK_CTRL of the AMC, as seen by the companion") },
    { HRDATAD (IRQ, comp.irq, 8, "interrupt sources") },
    { DRDATAD (OORCOUNT, comp.oor_count, 32, "accesses out of the memory") },
    { NULL }
};

static MTAB comp_mod[] = {
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_VALR, 0, "MEM", "MEM=n", &comp_set_mem, &comp_show_mem, NULL,
      "memory of the companion, in MB" },
    { 0 }
};

static const char *comp_description (DEVICE *dptr)
{
    return "companion FPGA";
}

DEVICE comp_dev = {
    "COMP", &comp_unit, comp_reg, comp_mod,
    1, 16, 36, 1, 16, 8,
    NULL, NULL, &comp_reset, NULL, NULL, NULL,
    NULL, DEV_DISABLE | DEV_DIS | DEV_DEBUG, 0,
    NULL, NULL, NULL, NULL, NULL, NULL,
    &comp_description
};
