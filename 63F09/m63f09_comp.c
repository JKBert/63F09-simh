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
#define GFX_END         0xD04000000ULL                  /* two views of 32 MiB : 3 and 4 bytes per pixel */

extern DEVICE comp_dev;

int m63f09_comp_link = 0;

static uint8 *comp_mem = NULL;
static uint32 comp_mb = 256;                            /* SET COMP MEM=n ; the memory is allocated at the first use */
static void comp_hw_reset (void);
static uint8 comp_ctrl = 0;                             /* LINK_CTRL of the AMC */
/* a broken pair of the link, for DBG_LINK only (the link itself keeps working) : SET COMP FAULT=A|OUT0..3|IN0..3|NONE */
static uint32 comp_fault = 0;
static const char *comp_fault_name[] = { "NONE", "A", "OUT0", "OUT1", "OUT2", "OUT3", "IN0", "IN1", "IN2", "IN3" };
static uint32 comp_alias_on = 1;                        /* slot 15, register 7 : the alias of the SoC without MMU */
static const m63f09_comp_slot_t *comp_slot[NSLOT];

static struct {
    uint32 data[NSLOT];                                 /* the register being written, byte by byte */
    uint8 have[NSLOT];
    uint16 tag[NSLOT];                                  /* register number and half */
    uint8 oor;                                          /* an access out of the memory has been made */
    t_uint64 oor_addr;
    uint32 oor_count;
    uint32 irq;                                         /* the levels of the interrupt sources */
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
    if (!(link_ctrl & 2))                               /* the link in reset : the alias comes back */
        comp_alias_on = 1;
    if (m63f09_comp_present () && (comp_ctrl & 2) && !(link_ctrl & 2))
        comp_hw_reset ();
    comp_ctrl = link_ctrl;
    m63f09_comp_link = m63f09_comp_present () && (link_ctrl & 1);
}

void m63f09_comp_slot (int slot, const m63f09_comp_slot_t *ops)
{
    comp_slot[slot] = ops;
}

/* register 6 of slot 15 : the bit n is the block of the slot n */
void m63f09_comp_irq (int slot, int level)
{
    if (level)
        comp.irq |= 1u << slot;
    else
        comp.irq &= ~(1u << slot);
    m63f09_irq (M63_LINE_IRQ, comp.irq != 0);
}

/* the level of the IOMMU, slot 10 */
static void comp_irq_iommu (int level)
{
    m63f09_comp_irq (10, level);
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
    case 7: return comp_alias_on;
    default: return 0xFFFFFFFF;
    }
}

static void map_wr (int reg, int hi, uint32 val)
{
    if (reg == 7 && !hi)
        comp_alias_on = val & 1;
    if ((reg & 7) == 2 && (val & 1)) {
        comp.oor = 0;
        comp.oor_count = 0;
    }
}

/* The link only (74F151.vhd) : the physical addresses $F_xxxx_xxxx of a SoC without MMU reach the memory ($F_0000_0000, 2 GiB), the
   frame memory ($F_D000_0000, 32 MiB) and the registers ($F_E000_0000, 512 KiB) */
t_addr m63f09_comp_alias (t_addr pa)
{
    t_uint64 a = pa;

    if (!comp_alias_on || (a >> 32) != 0xF)
        return pa;
    if (!(a & 0x80000000u))
        return (t_addr) (a & 0x7FFFFFFFu);
    if ((a & 0xFFF80000u) == 0xE0000000u)
        return (t_addr) (0xE00000000ULL | (a & 0x7FFFF));
    if ((a & 0xFE000000u) == 0xD0000000u)
        return (t_addr) (0xD00000000ULL | (a & 0x1FFFFFF));
    return pa;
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
        if (m63f09_mt_active)                           /* the world is stopped : allocated here, not by two cores at once */
            m63f09_comp_prepare ();
    }
}

static void icap_reset (void)
{
    memset (&icap, 0, sizeof (icap));
}

static const m63f09_comp_slot_t icap_slot = { icap_rd, icap_wr, icap_reset, 0 };

/* Before the cores run in several host threads : what would be allocated at the first use (the memory of the companion and
   the frame memory of the 63F45) */
void m63f09_comp_prepare (void)
{
    if (!m63f09_comp_present ())
        return;
    if (!comp_mem)
        comp_mem = (uint8 *) calloc ((size_t) comp_mb << 20, 1);
    (void) m63f09_gfx_ptr (0);
}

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

/* Slot 10 : the IOMMU 63F68 (SPEC_IOMMU.md), SET COMP IOMMU ; without it the slot reads as ones and nothing is filtered (the
   companion before the IOMMU).  Clients 1 to 8 (SATA ports, parity, PCIe, Ethernet, USB), 4 windows of pages of 4 KB each, closed
   after a reset.  A refused write does nothing, a refused read gives zeros. */
#define IOM_ID          0x63F68001u
#define IOM_NW          4

static struct {
    uint32 first[M63F09_IOM_CLIENTS][IOM_NW], last[M63F09_IOM_CLIENTS][IOM_NW];
    uint32 flag, info, count;
} iom;

static uint32 comp_iommu = 1;

static void iom_reset (void)
{
    memset (&iom, 0, sizeof (iom));
}

static uint32 iom_rd (int reg, int hi)
{
    if (!comp_iommu)
        return 0xFFFFFFFF;
    if (reg >= 32) {
        int c = (reg - 32) / IOM_NW, w = (reg - 32) % IOM_NW;

        return hi ? iom.last[c][w] : iom.first[c][w];
    }
    if (hi)
        return 0;
    switch (reg) {
    case 0: return IOM_ID;
    case 1: return (IOM_NW << 8) | M63F09_IOM_CLIENTS;
    case 2: return iom.flag;
    case 3: return iom.info;
    case 4: return iom.count;
    case 5: return 0xFF;                                /* the closes are applied at once */
    default: return 0;
    }
}

static void iom_wr (int reg, int hi, uint32 val)
{
    if (!comp_iommu)
        return;
    if (reg >= 32) {
        int c = (reg - 32) / IOM_NW, w = (reg - 32) % IOM_NW;
        int open = (iom.last[c][w] >> 31) & 1;

        if (!hi) {
            if (!open)
                iom.first[c][w] = val & 0xFFFFFF;
        }
        else if (!(val >> 31))
            iom.last[c][w] &= 0x7FFFFFFF;
        else if (!open)
            iom.last[c][w] = val & 0xE0FFFFFF;
    }
    else if (reg == 2 && !hi && (val & 1)) {
        iom.flag = 0;
        iom.count = 0;
    }
    comp_irq_iommu (iom.flag);
}

static const m63f09_comp_slot_t iom_slot = { iom_rd, iom_wr, iom_reset, 1 };

/* may the client read (wr 0) or write the page of the address */
static int iom_allowed (int client, t_uint64 a, int wr)
{
    uint32 page = (uint32) (a >> 12), right = wr ? (1u << 30) : (1u << 29);
    int w;

    if (!comp_iommu || client == 0)
        return 1;
    for (w = 0; w < IOM_NW; w++) {
        uint32 last = iom.last[client - 1][w];

        if ((last >> 31) && (last & right) && page >= iom.first[client - 1][w] && page <= (last & 0xFFFFFF))
            return 1;
    }
    if (!iom.flag) {
        iom.flag = 1;
        iom.info = ((uint32) wr << 31) | ((uint32) client << 24) | (page & 0xFFFFFF);
        comp_irq_iommu (1);
    }
    if (iom.count != 0xFFFFFFFF && (a & 63) == 0)       /* about one per line */
        iom.count++;
    return 0;
}

void m63f09_comp_dma_rd (int client, t_uint64 a, uint8 *buf, uint32 n)
{
    uint32 i;

    for (i = 0; i < n; i++) {
        t_uint64 at = (a + i) & PA_MASK;
        uint8 *p;

        if (!iom_allowed (client, at, 0)) {
            buf[i] = 0;
            continue;
        }
        p = dma_ptr (at);
        if (p)
            buf[i] = *p;
        else {
            buf[i] = 0xFF;
            comp_oor (at);
        }
    }
}

void m63f09_comp_dma_wr (int client, t_uint64 a, const uint8 *buf, uint32 n)
{
    uint32 i;

    for (i = 0; i < n; i++) {
        t_uint64 at = (a + i) & PA_MASK;
        uint8 *p;

        if (!iom_allowed (client, at, 1))
            continue;
        p = dma_ptr (at);
        if (p)
            *p = buf[i];
        else
            comp_oor (at);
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
    *val = (uint8) (v >> (8 * (3 - (pa & 3))));         /* big endian, as the processor sees them */
    return 0;
}

/* the bytes are gathered by their address, the lowest first ; the registers are big endian */
static uint32 comp_swap (uint32 v)
{
    return (v << 24) | ((v & 0xFF00u) << 8) | ((v >> 8) & 0xFF00u) | (v >> 24);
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
            s->wr (tag >> 1, hi, comp_swap (comp.data[slot]));
    }
    return 0;
}

/* The debug master 63F99 (63F99.vhd ; protocol : tools/cp_proto.py of the companion and SPEC_MONITEUR.md, section 10), on the serial
   line of the ACIA1 while LINK_CTRL bit 2 = 0.  It depends on the oscillator of the companion only : the memory answers even while the
   link is held in reset (the registers do not, in this model).  Request $A5 CMD LEN(2) ADDR(5) data CRC ; response $5A STATUS LEN(2)
   data CRC.  1.5 Mbaud : a byte sent at another rate is lost.  A request that stops for 10 ms is forgotten.  Not modelled : the time of
   the accesses, the time-out of the internal bus, the effect of the command RESET. */
#define DBG_MAXLEN      256
#define DBG_INFO        0
#define DBG_RD          1
#define DBG_WR          2
#define DBG_FILL        3
#define DBG_CRC         4
#define DBG_MEMTEST     5
#define DBG_RESET       6
#define DBG_LINK        7
#define DBG_ST_OK       0
#define DBG_ST_CRC      1
#define DBG_ST_OP       2
#define DBG_ST_LEN      3

static struct {
    uint8 req[9 + DBG_MAXLEN + 2], rsp[4 + DBG_MAXLEN + 2];
    uint32 n;                                           /* bytes of the request received */
    uint32 rn, rp;                                      /* bytes of the response, and sent */
    double last;
} dbg;

static uint16 dbg_crc16 (const uint8 *p, uint32 n)
{
    uint32 c = 0xFFFF, i;
    int b;

    for (i = 0; i < n; i++)
        for (c ^= (uint32) p[i] << 8, b = 0; b < 8; b++)
            c = (c & 0x8000) ? ((c << 1) ^ 0x1021) & 0xFFFF : (c << 1) & 0xFFFF;
    return (uint16) c;
}

static uint8 dbg_get (t_uint64 a)
{
    uint8 v = 0xFF, *p = dma_ptr (a);

    if (p)
        return *p;
    if ((comp_ctrl & 2) && (p = m63f09_comp_ptr ((t_addr) a)) != NULL)
        return *p;
    m63f09_comp_rd ((t_addr) a, &v);
    return v;
}

static void dbg_put (t_uint64 a, uint8 v)
{
    uint8 *p = dma_ptr (a);

    if (!p && (comp_ctrl & 2))
        p = m63f09_comp_ptr ((t_addr) a);
    if (p)
        *p = v;
    else
        m63f09_comp_wr ((t_addr) a, v);
}

static void dbg_respond (int status, const uint8 *data, uint32 n)
{
    uint16 c;

    dbg.rsp[0] = 0x5A;
    dbg.rsp[1] = (uint8) status;
    dbg.rsp[2] = (uint8) (n >> 8);
    dbg.rsp[3] = (uint8) n;
    if (n)
        memcpy (dbg.rsp + 4, data, n);
    c = dbg_crc16 (dbg.rsp, 4 + n);
    dbg.rsp[4 + n] = (uint8) (c >> 8);
    dbg.rsp[5 + n] = (uint8) c;
    dbg.rn = 6 + n;
    dbg.rp = 0;
}

static uint32 dbg_be32 (const uint8 *p)
{
    return ((uint32) p[0] << 24) | ((uint32) p[1] << 16) | ((uint32) p[2] << 8) | p[3];
}

/* The word written by MEMTEST in its first pass, at the word address w (PATTERN of 63F99.vhd) */
static t_uint64 dbg_pattern (uint32 w)
{
    uint32 hi = ((~w & 0xFFFF) << 16) | (w >> 16);

    return ((t_uint64) hi << 32) | (w ^ 0xA55AC33Cu);
}

static void dbg_memtest (t_uint64 a, uint32 total)
{
    uint8 res[9];
    uint32 errs = 0, o, pass;
    t_uint64 bad = 0xFFFFFFFFFFULL, w, got;
    int i;

    for (pass = 0; pass < 4; pass++)                    /* write, check, write inverted, check */
        for (o = 0; o < total; o += 8) {
            w = dbg_pattern ((uint32) ((a + o) >> 3));
            if (pass >= 2)
                w = ~w;
            if (!(pass & 1))
                for (i = 0; i < 8; i++)
                    dbg_put ((a + o + i) & PA_MASK, (uint8) (w >> (8 * i)));
            else {
                for (got = 0, i = 0; i < 8; i++)
                    got |= (t_uint64) dbg_get ((a + o + i) & PA_MASK) << (8 * i);
                if (got != w && errs++ == 0)
                    bad = a + o;
            }
        }
    for (i = 0; i < 4; i++)
        res[i] = (uint8) (errs >> (24 - 8 * i));
    for (i = 0; i < 5; i++)
        res[4 + i] = (uint8) (bad >> (32 - 8 * i));
    dbg_respond (DBG_ST_OK, res, 9);
}

static void dbg_execute (uint32 len)
{
    uint8 cmd = dbg.req[1], *data = dbg.req + 9, res[DBG_MAXLEN];
    uint32 op = cmd & 15, width = 1u << ((cmd >> 4) & 3), total = 0, i, crc;
    t_uint64 a = 0;
    int b, released = (comp_ctrl & 2) != 0;

    for (i = 4; i < 9; i++)
        a = (a << 8) | dbg.req[i];
    if (len > DBG_MAXLEN || (cmd & 0xC0) || (a >> 36)) {
        dbg_respond (DBG_ST_LEN, NULL, 0);
        return;
    }
    switch (op) {
    case DBG_INFO:                                      /* "63CP", version 1, MAXLEN, STATUS_IN */
        memcpy (res, "63CP\0\1\1\0\0\0\0", 11);
        res[11] = (uint8) (0x02 | (released ? 0x3C : 0) | (m63f09_comp_link ? 0x01 : 0));
        dbg_respond (DBG_ST_OK, res, 12);
        return;
    case DBG_RD:
        total = (len == 2) ? (uint32) ((data[0] << 8) | data[1]) : 0;
        if (len != 2 || total > DBG_MAXLEN)
            break;
        goto aligned;
    case DBG_WR:
        total = len;
        goto aligned;
    case DBG_FILL:
        if (len != 4 + width)
            break;
        total = dbg_be32 (data);
        goto aligned;
    case DBG_CRC:
        if (len != 4)
            break;
        total = dbg_be32 (data);
        for (crc = 0xFFFFFFFFu, i = 0; i < total; i++)
            for (crc ^= dbg_get ((a + i) & PA_MASK), b = 0; b < 8; b++)
                crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
        crc = ~crc;
        for (i = 0; i < 4; i++)
            res[i] = (uint8) (crc >> (24 - 8 * i));
        dbg_respond (DBG_ST_OK, res, 4);
        return;
    case DBG_MEMTEST:
        total = (len == 4) ? dbg_be32 (data) : 0;
        if (total == 0 || (total & 7) || (a & 7))
            break;
        dbg_memtest (a, total);
        return;
    case DBG_RESET:
        if (len != 1)
            break;
        dbg_respond (DBG_ST_OK, NULL, 0);
        return;
    case DBG_LINK:                                      /* flags, lanes locked in the SoC, in the companion, 0 */
        memset (res, 0, 4);
        if (released) {
            res[0] = 0x3B;                              /* up, RST_n, clock, trained, frame of the SoC seen */
            res[1] = 0x0F;
            res[2] = 0x1F;
            if (comp_fault >= 1 && comp_fault <= 5) {   /* SoC to companion : not trained, no frame */
                res[0] = 0x1C;
                res[1] = 0;
                res[2] &= (uint8) ~(1u << (comp_fault - 1));
            } else if (comp_fault >= 6)
                res[1] &= (uint8) ~(1u << (comp_fault - 6));
        }
        dbg_respond (DBG_ST_OK, res, 4);
        return;
    default:
        dbg_respond (DBG_ST_OP, NULL, 0);
        return;
    }
    dbg_respond (DBG_ST_LEN, NULL, 0);
    return;
aligned:
    if ((total & (width - 1)) || (a & (width - 1))) {
        dbg_respond (DBG_ST_LEN, NULL, 0);
        return;
    }
    if (op == DBG_RD) {
        for (i = 0; i < total; i++)
            res[i] = dbg_get ((a + i) & PA_MASK);
        dbg_respond (DBG_ST_OK, res, total);
        return;
    }
    for (i = 0; i < total; i++)
        dbg_put ((a + i) & PA_MASK, op == DBG_WR ? data[i] : data[4 + (i & (width - 1))]);
    dbg_respond (DBG_ST_OK, NULL, 0);
}

void m63f09_comp_dbg_rx (uint8 byte, uint32 baud)
{
    double now = sim_gtime ();
    uint32 len;
    uint16 c;

    if (!m63f09_comp_present () || baud < 1455000 || baud > 1545000 || dbg.rp < dbg.rn)
        return;                                         /* absent, wrong rate, or answering (RTS_n high) */
    if (dbg.n && now - dbg.last > (double) m63f09_cpu_hz / 100.0)
        dbg.n = 0;
    dbg.last = now;
    if (dbg.n == 0 && byte != 0xA5)
        return;
    len = (dbg.n >= 4) ? (uint32) ((dbg.req[2] << 8) | dbg.req[3]) : 0;
    if (dbg.n < sizeof (dbg.req))
        dbg.req[dbg.n] = byte;
    dbg.n++;
    if (dbg.n < 4)
        return;
    len = (uint32) ((dbg.req[2] << 8) | dbg.req[3]);
    if (dbg.n < 9 + len + 2)
        return;
    if (len <= DBG_MAXLEN) {
        c = dbg_crc16 (dbg.req, 9 + len);
        if (dbg.n == 9 + len + 2 && dbg.req[9 + len] == (uint8) (c >> 8) && byte == (uint8) c)
            dbg_execute (len);
        else
            dbg_respond (DBG_ST_CRC, NULL, 0);
    } else
        dbg_respond (DBG_ST_LEN, NULL, 0);              /* a request longer than the buffer : its CRC is not checked here */
    dbg.n = 0;
}

int m63f09_comp_dbg_pending (void)
{
    return dbg.rp < dbg.rn;
}

int m63f09_comp_dbg_tx (void)
{
    return dbg.rp < dbg.rn ? dbg.rsp[dbg.rp++] : -1;
}

static t_stat comp_reset (DEVICE *dptr)
{
    memset (&dbg, 0, sizeof (dbg));
    m63f09_comp_slot (7, &icap_slot);
    m63f09_comp_slot (15, &map_slot);
    m63f09_comp_slot (10, &iom_slot);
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
    /* 40 GB, the largest DDR4 ; the host gives only what is touched */
    mb = get_uint (cptr, 10, 40960, &r);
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
    { HRDATAD (ALIAS, comp_alias_on, 1, "alias of the SoC without MMU") },
    { NULL }
};

static t_stat comp_set_fault (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    uint32 i;

    for (i = 0; cptr && i < sizeof (comp_fault_name) / sizeof (comp_fault_name[0]); i++)
        if (sim_strcasecmp (cptr, comp_fault_name[i]) == 0) {
            comp_fault = i;
            return SCPE_OK;
        }
    return SCPE_ARG;
}

static t_stat comp_show_fault (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "fault=%s", comp_fault_name[comp_fault]);
    return SCPE_OK;
}

static t_stat comp_set_iommu (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    if (cptr)
        return SCPE_ARG;
    comp_iommu = (uint32) val;
    iom_reset ();
    comp_irq_iommu (0);
    return SCPE_OK;
}

static t_stat comp_show_iommu (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, comp_iommu ? "IOMMU" : "no IOMMU");
    return SCPE_OK;
}

static MTAB comp_mod[] = {
    { MTAB_XTD | MTAB_VDV, 1, "IOMMU", "IOMMU", &comp_set_iommu, &comp_show_iommu, NULL, "protection of the DMA (63F68)" },
    { MTAB_XTD | MTAB_VDV, 0, NULL, "NOIOMMU", &comp_set_iommu, NULL, NULL, "no protection" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO | MTAB_VALR, 0, "FAULT", "FAULT=pair", &comp_set_fault, &comp_show_fault, NULL,
      "broken pair of the link seen by cp link" },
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
