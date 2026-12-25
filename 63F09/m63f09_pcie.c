/* m63f09_pcie.c: PCIe 63F70 of the companion FPGA, and a test card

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

   Source: the VHDL of the companion (63F70.vhd), PCIE.md and the card of the test bench (PCIE4_MODEL.vhd).  Registers in the
   slot 2 of the companion ; the windows of the processor (ECAM, memory 32 bits, memory 64 bits, I/O) are in the physical space of
   36 bits and hide the DDR4 under them.  SET PCIE CARD puts a card under the root port (bus 1, device 0, function 0) ; without
   it the link is down.
   Each byte of the processor is a transaction of its own (a byte enable), as on the link of the SoC.
   The card : 10EE:ABCD ; BAR0 : memory of 64 KiB (32 bits, $E0000000), BAR2 : memory of 64 KiB (64 bits, $A00000000), BAR4 : 4 KiB
   of I/O (address 0).  The BARs can be sized and moved ; the card answers its BARs once the command register (bits 0, 1) says so.
   In the BAR0, words of 32 bits, little-endian as on the bus (a write of the byte 3 of a word starts the action) :
     $F00 : send an MSI of that value to the address of $F30 / $F34 (default $C0000000) ; $F04 : send the message of that type
     (3 Assert_INTA, 4 Deassert_INTA, ... 9, 10 for INTD) ; $F10 / $F14 : address of the DMA ; $F18 : its length in words (1 to
     16) ; $F1C : seed ; $F20 : DMA write of seed + $01010101 * i ; $F24 : DMA read, the words stored from $800 ; $F28 : reads done.
   Unlike the card of the VHDL bench, whose actions need the whole word in one transaction (the processor cannot do that through
   the windows), this one acts on the last byte.  Not modelled: a switch (no bus behind the card), the timeouts, the errors.
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"

#define ID_63F70        0x63F70001u
#define BAR_SIZE        0x10000
#define IO_SIZE         0x1000

enum { W_ECAM, W_MEM32, W_MEM64, W_IO };

extern DEVICE pcie_dev;
static UNIT pcie_unit;

static struct {
    uint32 enable, sec, sub, link_en;
    uint32 base_lo[4], base_hi[4], log2[4], pci_lo[4], pci_hi[4];
    uint32 msi_lo, msi_hi, msi_log2, hole_lo, hole_hi, hole_log2;
    uint32 n_rd, n_wr, n_cfg, n_err;
    uint32 pend[2], mask[2], msi_addr, msi_data, n_msi, n_drop, n_bad, intx_cnt[4], intx_en, n_intx;
} g;

static int card_present = 0;                            /* 1 : the test card ; 2 : the AHCI card */
static uint8 root_cfg[4096], card_cfg[4096];
static uint8 bar0[BAR_SIZE], bar2[BAR_SIZE], io[IO_SIZE];
static uint32 todo;                     /* actions of the card : bit (offset - $F00) / 4 */

static uint32 le32 (const uint8 *p)
{
    return p[0] | ((uint32) p[1] << 8) | ((uint32) p[2] << 16) | ((uint32) p[3] << 24);
}

static void put_le32 (uint8 *p, uint32 v)
{
    p[0] = (uint8) v;
    p[1] = (uint8) (v >> 8);
    p[2] = (uint8) (v >> 16);
    p[3] = (uint8) (v >> 24);
}

static int link_up (void)
{
    return card_present && g.link_en;
}

static uint32 intx_lines (void)
{
    uint32 i, m = 0;

    for (i = 0; i < 4; i++)
        m |= (uint32) (g.intx_cnt[i] != 0) << i;
    return m;
}

static uint32 irq_bits (void)
{
    return (uint32) (((g.pend[0] & g.mask[0]) | (g.pend[1] & g.mask[1])) != 0) | ((uint32) ((intx_lines () & g.intx_en) != 0) << 1);
}

static void pcie_irq (void)
{
    m63f09_comp_irq (5, irq_bits () != 0);
}

/* ---------------------------------------------------------------- what the card sends */

static int in_range (t_uint64 a, uint32 lo, uint32 hi, uint32 log2)
{
    t_uint64 base = ((t_uint64) hi << 32) | lo;

    return log2 < 64 && (a >> log2) == (base >> log2);
}

/* A memory write of the card at the bus address a */
static void card_write (t_uint64 a, const uint8 *d, uint32 n)
{
    if (in_range (a, g.msi_lo, g.msi_hi, g.msi_log2)) {
        if (n != 4)
            g.n_bad++;
        else {
            uint32 v = le32 (d) & 63;

            g.pend[v >> 5] |= 1u << (v & 31);
            g.msi_addr = (uint32) a;
            g.msi_data = le32 (d);
            g.n_msi++;
            pcie_irq ();
        }
    }
    else if (in_range (a, g.hole_lo, g.hole_hi, g.hole_log2))
        g.n_drop++;
    else
        m63f09_comp_dma_wr (M63F09_IOM_PCIE, a, d, n);
}

static t_stat pcie_svc (UNIT *uptr)
{
    uint32 t = todo, i;
    uint8 d[64];
    t_uint64 dma = ((t_uint64) le32 (bar0 + 0xF14) << 32) | le32 (bar0 + 0xF10);
    uint32 len = le32 (bar0 + 0xF18) & 31;

    todo = 0;
    if (!link_up () || !(card_cfg[4] & 4))              /* bus master */
        return SCPE_OK;
    if (len > 16)
        len = 16;
    if (t & (1u << 8)) {                                /* $F20 : DMA write, before the interrupt that announces it */
        for (i = 0; i < len; i++)
            put_le32 (d + 4 * i, le32 (bar0 + 0xF1C) + 0x01010101u * i);
        card_write (dma, d, 4 * len);
    }
    if (t & (1u << 9)) {                                /* $F24 : DMA read ; an address of the hole is answered UR */
        if (!in_range (dma, g.msi_lo, g.msi_hi, g.msi_log2) && !in_range (dma, g.hole_lo, g.hole_hi, g.hole_log2)) {
            m63f09_comp_dma_rd (M63F09_IOM_PCIE, dma, bar0 + 0x800, 4 * len);
            put_le32 (bar0 + 0xF28, le32 (bar0 + 0xF28) + 1);
        }
    }
    if (t & 1)                                          /* $F00 : MSI */
        card_write (((t_uint64) le32 (bar0 + 0xF34) << 32) | le32 (bar0 + 0xF30), bar0 + 0xF00, 4);
    if (t & 2) {                                        /* $F04 : a message */
        uint32 type = le32 (bar0 + 0xF04) & 31;

        if (type >= 3 && type <= 10) {
            uint32 line = (type - 3) / 2;

            g.n_intx++;
            if (type & 1) {
                if (g.intx_cnt[line] < 255)
                    g.intx_cnt[line]++;
            }
            else if (g.intx_cnt[line])
                g.intx_cnt[line]--;
            pcie_irq ();
        }
    }
    return SCPE_OK;
}

/* ---------------------------------------------------------------- the card */

/* The writable bits of a byte of the configuration space of the card */
static uint8 card_mask (uint32 r)
{
    static const uint8 bar[24] = { 0, 0, 0xFF, 0xFF,  0, 0, 0, 0,  0, 0, 0xFF, 0xFF,  0xFF, 0xFF, 0xFF, 0xFF,
                                   0, 0xF0, 0xFF, 0xFF,  0, 0, 0, 0 };

    if (card_present == 2) {                            /* BAR5 : 8 KiB of memory */
        static const uint8 abar[4] = { 0, 0xE0, 0xFF, 0xFF };

        if (r >= 0x10 && r < 0x28)
            return r >= 0x24 ? abar[r - 0x24] : 0;
    }
    if (r >= 0x10 && r < 0x28)
        return bar[r - 0x10];
    return r == 4 ? 0x07 : r == 5 ? 0x04 : r == 0x0C || r == 0x3C || r >= 0x40 ? 0xFF : 0;
}

static void card_reset (void)
{
    memset (card_cfg, 0, sizeof (card_cfg));
    put_le32 (card_cfg + 0x00, 0xABCD10EE);
    put_le32 (card_cfg + 0x08, 0xFF000000);             /* class : unassigned */
    put_le32 (card_cfg + 0x10, 0xE0000000);             /* BAR0 : memory, 32 bits */
    put_le32 (card_cfg + 0x18, 0x0000000C);             /* BAR2, BAR3 : memory, 64 bits, prefetchable */
    put_le32 (card_cfg + 0x1C, 0x0000000A);
    put_le32 (card_cfg + 0x20, 0x00000001);             /* BAR4 : I/O */
    card_cfg[0x3D] = 1;                                 /* INTA */
    if (card_present == 2) {
        put_le32 (card_cfg + 0x00, 0x2922ABCD);
        put_le32 (card_cfg + 0x08, 0x01060100);         /* class : SATA, AHCI */
        memset (card_cfg + 0x10, 0, 24);
        put_le32 (card_cfg + 0x24, 0xE0000000);
    }
    m63f09_ahci_reset ();
    m63f09_ahci_master (0);
    memset (bar0, 0, sizeof (bar0));
    memset (bar2, 0, sizeof (bar2));
    memset (io, 0, sizeof (io));
    put_le32 (bar0 + 0xF30, 0xC0000000);
    todo = 0;
    sim_cancel (&pcie_unit);
}

/* A byte of the card at the address a of the bus, memory (kind 0) or I/O (kind 1) : 0 when no BAR answers */
static uint8 *card_byte (int kind, t_uint64 a, uint32 *off)
{
    if (kind == 1) {
        uint32 b = le32 (card_cfg + 0x20) & ~0xFFFu;

        if (!(card_cfg[4] & 1) || a < b || a >= (t_uint64) b + IO_SIZE)
            return NULL;
        *off = IO_SIZE;                                 /* no action */
        return io + (a - b);
    }
    if (card_present == 2)
        return NULL;                                    /* its registers : see m63f09_pcie_access */
    if (card_cfg[4] & 2) {
        t_uint64 b0 = le32 (card_cfg + 0x10) & ~0xFFFFu;
        t_uint64 b2 = ((t_uint64) le32 (card_cfg + 0x1C) << 32) | (le32 (card_cfg + 0x18) & ~0xFFFFu);

        if (a >= b0 && a < b0 + BAR_SIZE) {
            *off = (uint32) (a - b0);
            return bar0 + *off;
        }
        if (a >= b2 && a < b2 + BAR_SIZE) {
            *off = BAR_SIZE;                            /* no action */
            return bar2 + (a - b2);
        }
    }
    return NULL;
}

/* ---------------------------------------------------------------- the windows of the processor */

static int window_of (t_uint64 pa, t_uint64 *off)
{
    int i, hit = -1;

    for (i = 0; i < 4; i++) {
        t_uint64 base = ((t_uint64) g.base_hi[i] << 32) | g.base_lo[i];

        if (g.log2[i] <= 36 && (pa >> g.log2[i]) == (base >> g.log2[i])) {
            *off = pa & (((t_uint64) 1 << g.log2[i]) - 1);
            if (g.enable & (1u << i))
                return i;
            hit = 4 + i;                                /* a window that is not enabled */
        }
    }
    return hit;
}

/* One byte of the processor at pa : 0 when pa is in no window (the memory), else 1, *val read or written */
int m63f09_pcie_access (t_uint64 pa, uint8 *val, int wr)
{
    t_uint64 off = 0, a;
    int w = window_of (pa, &off);
    uint8 *p = NULL;
    uint32 o = 0;

    if (w < 0)
        return 0;
    if (w >= 4)                                         /* bus error : all ones, the write is lost */
        ;
    else if (w == W_ECAM) {
        uint32 bus = (uint32) (off >> 20) & 0xFF, dev = (uint32) (off >> 15) & 31, fn = (uint32) (off >> 12) & 7;
        uint32 r = (uint32) off & 0xFFF;

        if (bus == 0 && dev == 0 && fn == 0) {          /* the root port itself, link up or not */
            g.n_cfg++;
            if (!wr)
                *val = root_cfg[r];
            else if (r >= 4)
                root_cfg[r] = *val;
            return 1;
        }
        if (bus >= g.sec && bus <= g.sub && !(bus == g.sec && dev) && bus != 0 && link_up ()) {
            g.n_cfg++;
            if (bus == g.sec && fn == 0) {
                if (!wr)
                    *val = card_cfg[r];
                else {
                    card_cfg[r] = (uint8) ((card_cfg[r] & ~card_mask (r)) | (*val & card_mask (r)));
                    if (card_present == 2 && r == 4)
                        m63f09_ahci_master ((card_cfg[4] & 4) != 0);
                }
                return 1;
            }
        }
    }
    else if (link_up ()) {
        a = (((t_uint64) g.pci_hi[w] << 32) | g.pci_lo[w]) + off;
        if (card_present == 2 && w != W_IO && (card_cfg[4] & 2)) {
            t_uint64 abar = le32 (card_cfg + 0x24) & ~0x1FFFu;

            if (a >= abar && a < abar + 0x2000) {
                m63f09_ahci_access ((uint32) (a - abar), val, wr);
                if (wr)
                    g.n_wr++;
                else
                    g.n_rd++;
                return 1;
            }
        }
        p = card_byte (w == W_IO, a, &o);
        if (p) {
            if (wr) {
                g.n_wr++;
                *p = *val;
                if (o >= 0xF00 && o < 0xF40 && (o & 3) == 3) {
                    uint32 r = (o - 0xF00) / 4;

                    if (r == 0 || r == 1 || r == 8 || r == 9) {
                        todo |= 1u << r;
                        if (!sim_is_active (&pcie_unit))
                            sim_activate (&pcie_unit, (int32) (2.0e-6 * (double) m63f09_cpu_hz) + 1);
                    }
                }
            }
            else {
                g.n_rd++;
                *val = *p;
            }
            return 1;
        }
    }
    g.n_err++;
    if (!wr)
        *val = 0xFF;
    return 1;
}

/* ---------------------------------------------------------------- the registers, slot 2 */

static uint32 pcie_rd (int reg, int hi)
{
    static const int wbase[4] = { 8, 12, 16, 24 };
    int i;

    for (i = 0; i < 4; i++) {
        int k = reg - wbase[i];

        if (k == 0) return g.base_lo[i];
        if (k == 1) return g.base_hi[i];
        if (k == 2) return g.log2[i];
        if (k == 3 && i != W_ECAM) return g.pci_lo[i];
        if (k == 4 && i == W_MEM64) return g.pci_hi[i];
    }
    switch (reg) {
    case 0: return ID_63F70;
    case 1: {
        uint32 ov = 0;
        int j;

        for (i = 0; i < 3; i++)
            for (j = i + 1; j < 4; j++) {
                uint32 l = g.log2[i] > g.log2[j] ? g.log2[i] : g.log2[j];

                if ((g.enable & (1u << i)) && (g.enable & (1u << j)) && l < 64 &&
                    ((((t_uint64) g.base_hi[i] << 32) | g.base_lo[i]) >> l) ==
                    ((((t_uint64) g.base_hi[j] << 32) | g.base_lo[j]) >> l))
                    ov = 1;
            }
        return 4 | ((uint32) link_up () << 1) | ov;
    }
    case 2: return g.enable;
    case 3: return g.sec;
    case 4: return g.sub;
    case 6: return g.link_en;
    case 28: return 1;
    case 32: return g.msi_lo;
    case 33: return g.msi_hi;
    case 34: return g.msi_log2;
    case 36: return g.hole_lo;
    case 37: return g.hole_hi;
    case 38: return g.hole_log2;
    case 40: return g.n_rd;
    case 41: return g.n_wr;
    case 42: return g.n_cfg;
    case 43: return g.n_err;
    case 44: case 45: return 0;                         /* no time out, no stray completion */
    case 48: return g.pend[0];
    case 49: return g.pend[1];
    case 50: return g.mask[0];
    case 51: return g.mask[1];
    case 52: return g.msi_addr;
    case 53: return g.msi_data;
    case 54: return g.n_msi;
    case 55: return g.n_drop;
    case 56: return g.n_bad;
    case 58: return intx_lines ();
    case 59: return g.intx_en;
    case 60: return irq_bits ();
    case 61: return g.n_intx;
    default: return 0xFFFFFFFF;                         /* a register that does not exist */
    }
}

static void pcie_wr (int reg, int hi, uint32 v)
{
    switch (reg) {
    case 2: g.enable = v & 15; break;
    case 3: g.sec = v & 0xFF; break;
    case 4: g.sub = v & 0xFF; break;
    case 6:
        g.link_en = v & 1;
        if (!g.link_en)
            memset (g.intx_cnt, 0, sizeof (g.intx_cnt));
        pcie_irq ();
        break;
    case 8: g.base_lo[W_ECAM] = v; break;
    case 9: g.base_hi[W_ECAM] = v & 15; break;
    case 10: g.log2[W_ECAM] = v & 63; break;
    case 12: g.base_lo[W_MEM32] = v; break;
    case 13: g.base_hi[W_MEM32] = v & 15; break;
    case 14: g.log2[W_MEM32] = v & 63; break;
    case 15: g.pci_lo[W_MEM32] = v; break;
    case 16: g.base_lo[W_MEM64] = v; break;
    case 17: g.base_hi[W_MEM64] = v & 15; break;
    case 18: g.log2[W_MEM64] = v & 63; break;
    case 19: g.pci_lo[W_MEM64] = v; break;
    case 20: g.pci_hi[W_MEM64] = v; break;
    case 24: g.base_lo[W_IO] = v; break;
    case 25: g.base_hi[W_IO] = v & 15; break;
    case 26: g.log2[W_IO] = v & 63; break;
    case 27: g.pci_lo[W_IO] = v; break;
    case 32: g.msi_lo = v; break;
    case 33: g.msi_hi = v; break;
    case 34: g.msi_log2 = v & 63; break;
    case 36: g.hole_lo = v; break;
    case 37: g.hole_hi = v; break;
    case 38: g.hole_log2 = v & 63; break;
    case 48: g.pend[0] &= ~v; pcie_irq (); break;
    case 49: g.pend[1] &= ~v; pcie_irq (); break;
    case 50: g.mask[0] = v; pcie_irq (); break;
    case 51: g.mask[1] = v; pcie_irq (); break;
    case 59: g.intx_en = v & 15; pcie_irq (); break;
    default: break;
    }
}

static void pcie_hw_reset (void)
{
    memset (&g, 0, sizeof (g));
    g.sec = 1;
    g.sub = 0xFF;
    g.link_en = 1;
    g.base_hi[W_ECAM] = 0xC; g.base_lo[W_ECAM] = 0x00000000; g.log2[W_ECAM] = 28;
    g.base_hi[W_MEM32] = 0xC; g.base_lo[W_MEM32] = 0x20000000; g.log2[W_MEM32] = 29; g.pci_lo[W_MEM32] = 0xE0000000;
    g.base_hi[W_MEM64] = 0xA; g.log2[W_MEM64] = 33; g.pci_hi[W_MEM64] = 0xA;
    g.base_hi[W_IO] = 0xC; g.base_lo[W_IO] = 0x10000000; g.log2[W_IO] = 16;
    g.msi_lo = 0xC0000000; g.msi_log2 = 12;
    g.hole_lo = 0xC0000000; g.hole_log2 = 30;
    memset (root_cfg, 0, sizeof (root_cfg));
    put_le32 (root_cfg + 0x00, 0x901110EE);
    put_le32 (root_cfg + 0x08, 0x06040000);             /* PCI bridge */
    root_cfg[0x0E] = 1;
    card_reset ();
    m63f09_comp_irq (5, 0);
}

static const m63f09_comp_slot_t pcie_slot = { pcie_rd, pcie_wr, pcie_hw_reset, 0 };

static t_stat pcie_reset (DEVICE *dptr)
{
    m63f09_comp_slot (2, &pcie_slot);
    pcie_hw_reset ();
    return SCPE_OK;
}

static t_stat pcie_set_card (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
    card_present = val;
    if (!val)
        memset (g.intx_cnt, 0, sizeof (g.intx_cnt));
    card_reset ();
    pcie_irq ();
    return SCPE_OK;
}

static t_stat pcie_show_card (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
    fprintf (st, "%s", card_present == 2 ? "AHCI card under the root port" : card_present ? "test card under the root port" : "no card");
    return SCPE_OK;
}

static UNIT pcie_unit = { UDATA (&pcie_svc, 0, 0) };

static REG pcie_reg[] = {
    { NULL }
};

static MTAB pcie_mod[] = {
    { MTAB_XTD | MTAB_VDV, 1, NULL, "CARD", &pcie_set_card, NULL, NULL, "A test card under the root port" },
    { MTAB_XTD | MTAB_VDV, 2, NULL, "AHCI", &pcie_set_card, NULL, NULL, "An AHCI SATA card (units AHCI0, AHCI1)" },
    { MTAB_XTD | MTAB_VDV, 0, NULL, "NOCARD", &pcie_set_card, NULL, NULL, "No card (default) : the link is down" },
    { MTAB_XTD | MTAB_VDV | MTAB_NMO, 0, "SLOT", NULL, NULL, &pcie_show_card, NULL, "What is plugged" },
    { 0 }
};

static const char *pcie_description (DEVICE *dptr)
{
    return "PCIe 63F70 of the companion";
}

DEVICE pcie_dev = {
    "PCIE", &pcie_unit, pcie_reg, pcie_mod,
    1, 16, 32, 1, 16, 8,
    NULL, NULL, &pcie_reset, NULL, NULL, NULL,
    NULL, DEV_DEBUG, 0, NULL, NULL, NULL, NULL, NULL, NULL, &pcie_description
};
