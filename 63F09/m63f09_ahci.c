/* m63f09_ahci.c: an AHCI SATA controller, as a card under the PCIe of the companion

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

   Source: the AHCI 1.3.1 specification, the part a boot driver uses.  SET PCIE AHCI plugs the card ; its two ports are the units
   AHCI0 and AHCI1 (ATTACH AHCI0 <file> ; SET AHCI1 CDROM).  ABAR is BAR5.  One command at a time by port, no NCQ, no interrupt.
   The addresses of the card are those of the memory of the companion.
*/

#include <string.h>
#include "m63f09_defs.h"

#define PORTS           2
#define SECTOR          512u
#define CDSECTOR        2048u
#define CHUNK           65536u
#define UNIT_V_CDROM    (UNIT_V_UF + 0)
#define UNIT_CDROM      (1u << UNIT_V_CDROM)

#define SIG_ATA         0x00000101u
#define SIG_ATAPI       0xEB140101u

extern DEVICE ahci_dev;

typedef struct {
    uint32 clb, clbu, fb, fbu, is, ie, cmd, tfd, serr, ci;
    uint8 key, asc, ascq, attention;
} AHCI_PORT;

static AHCI_PORT ap[PORTS];
static uint32 ghc;
static uint8 buf[CHUNK];
static int bus_master = 0;                              /* the command register of the card */

static t_stat ahci_svc (UNIT *uptr);

static UNIT ahci_unit[PORTS] = {
    { UDATA (&ahci_svc, UNIT_ATTABLE | UNIT_FIX, 0) },
    { UDATA (&ahci_svc, UNIT_ATTABLE | UNIT_FIX, 0) },
};

static int optical (int p)
{
    return (ahci_unit[p].flags & UNIT_CDROM) != 0;
}

static int present (int p)
{
    return optical (p) || (ahci_unit[p].flags & UNIT_ATT);
}

static uint32 le32 (const uint8 *p)
{
    return p[0] | ((uint32) p[1] << 8) | ((uint32) p[2] << 16) | ((uint32) p[3] << 24);
}

static void le16_at (uint32 word, uint32 v)
{
    buf[2 * word] = (uint8) v;
    buf[2 * word + 1] = (uint8) (v >> 8);
}

static void be32_at (uint8 *q, uint32 v)
{
    q[0] = (uint8) (v >> 24);
    q[1] = (uint8) (v >> 16);
    q[2] = (uint8) (v >> 8);
    q[3] = (uint8) v;
}

static void name_at (uint32 word, uint32 words, const char *s)
{
    uint32 i, l = (uint32) strlen (s);

    for (i = 0; i < 2 * words; i++)
        buf[2 * word + (i ^ 1)] = (uint8) (i < l ? s[i] : ' ');
}

/* the table of the pieces of the data of a command */
typedef struct {
    t_uint64 table;
    uint32 entries, entry, done, total;
} PRDT;

/* n bytes between buf and the buffers of the command ; 0 when they are full */
static uint32 data (PRDT *t, uint8 *p, uint32 n, int to_memory)
{
    uint32 moved = 0;

    while (moved < n && t->entry < t->entries) {
        uint8 e[16];
        uint32 size, k;
        t_uint64 a;

        m63f09_comp_dma_rd (M63F09_IOM_PCIE, t->table + 0x80 + 16 * t->entry, e, 16);
        a = ((t_uint64) le32 (e + 4) << 32) | le32 (e);
        size = (le32 (e + 12) & 0x3FFFFF) + 1;
        k = size - t->done < n - moved ? size - t->done : n - moved;
        if (to_memory)
            m63f09_comp_dma_wr (M63F09_IOM_PCIE, a + t->done, p + moved, k);
        else
            m63f09_comp_dma_rd (M63F09_IOM_PCIE, a + t->done, p + moved, k);
        moved += k;
        t->done += k;
        if (t->done >= size) {
            t->entry++;
            t->done = 0;
        }
    }
    t->total += moved;
    return moved;
}

static int sense (int p, uint8 key, uint8 asc)
{
    ap[p].key = key;
    ap[p].asc = asc;
    return key;
}

/* a packet of SCSI : the sense key, 0 : done */
static int packet (int p, const uint8 *b, PRDT *t)
{
    UNIT *u = &ahci_unit[p];
    uint32 op = b[0], i, n, lba, blocks;

    if (op == 0x03) {
        memset (buf, 0, 18);
        buf[0] = 0x70;
        buf[2] = ap[p].key;
        buf[7] = 10;
        buf[12] = ap[p].asc;
        data (t, buf, b[4] < 18 ? b[4] : 18, 1);
        sense (p, 0, 0);
        return 0;
    }
    if (ap[p].attention) {
        ap[p].attention = 0;
        return sense (p, 6, 0x28);
    }
    if (!(u->flags & UNIT_ATT))
        return sense (p, 2, 0x3A);
    blocks = (uint32) (sim_fsize_ex (u->fileref) / CDSECTOR);
    switch (op) {
    case 0x00:
        break;
    case 0x25:
        be32_at (buf, blocks - 1);
        be32_at (buf + 4, CDSECTOR);
        data (t, buf, 8, 1);
        break;
    case 0x28:
        lba = ((uint32) b[2] << 24) | ((uint32) b[3] << 16) | ((uint32) b[4] << 8) | b[5];
        n = ((uint32) b[7] << 8) | b[8];
        if (lba > blocks || n > blocks - lba)
            return sense (p, 5, 0x21);
        sim_fseeko (u->fileref, (t_offset) lba * CDSECTOR, SEEK_SET);
        for (i = 0; i < n; i++) {
            if (sim_fread (buf, 1, CDSECTOR, u->fileref) != CDSECTOR)
                return sense (p, 3, 0x11);
            if (data (t, buf, CDSECTOR, 1) != CDSECTOR)
                break;
        }
        break;
    default:
        return sense (p, 5, 0x20);
    }
    return sense (p, 0, 0);
}

static void identify (int p)
{
    t_uint64 n = (ahci_unit[p].flags & UNIT_ATT) ? sim_fsize_ex (ahci_unit[p].fileref) / SECTOR : 0;
    uint32 i;

    memset (buf, 0, SECTOR);
    if (optical (p)) {
        le16_at (0, 0x85C0);
        name_at (27, 20, "SIMH AHCI CDROM");
    }
    else {
        le16_at (0, 0x0040);
        name_at (27, 20, "SIMH AHCI DISK");
        le16_at (83, 0x7400);
        for (i = 0; i < 4; i++)
            le16_at (100 + i, (uint32) (n >> (16 * i)));
    }
    le16_at (49, 0x0300);
}

/* the command of the slot 0 */
static void command (int p)
{
    AHCI_PORT *s = &ap[p];
    UNIT *u = &ahci_unit[p];
    uint8 h[32], cfis[20], cdb[16];
    PRDT t;
    uint32 op, count, done = 0;
    t_uint64 lba;
    int err = 0;

    m63f09_comp_dma_rd (M63F09_IOM_PCIE, ((t_uint64) s->clbu << 32) | s->clb, h, 32);
    memset (&t, 0, sizeof (t));
    t.table = (((t_uint64) le32 (h + 12) << 32) | le32 (h + 8)) & ~(t_uint64) 0x7F;
    t.entries = le32 (h) >> 16;
    m63f09_comp_dma_rd (M63F09_IOM_PCIE, t.table, cfis, sizeof (cfis));
    m63f09_comp_dma_rd (M63F09_IOM_PCIE, t.table + 0x40, cdb, sizeof (cdb));
    op = cfis[2];
    lba = cfis[4] | ((uint32) cfis[5] << 8) | ((uint32) cfis[6] << 16) | ((t_uint64) cfis[8] << 24) |
          ((t_uint64) cfis[9] << 32) | ((t_uint64) cfis[10] << 40);
    count = cfis[12] | ((uint32) cfis[13] << 8);
    if (cfis[0] != 0x27 || !(cfis[1] & 0x80))
        err = 1;
    else if (op == 0xA0 && optical (p))
        err = packet (p, cdb, &t) != 0;
    else if ((op == 0xEC && !optical (p)) || (op == 0xA1 && optical (p))) {
        identify (p);
        data (&t, buf, SECTOR, 1);
    }
    else if ((op == 0x25 || op == 0x35) && !optical (p)) {
        t_uint64 n = count ? count : 65536, size = sim_fsize_ex (u->fileref) / SECTOR;

        if (lba > size || n > size - lba)
            err = 1;
        else {
            sim_fseeko (u->fileref, (t_offset) lba * SECTOR, SEEK_SET);
            while (!err && n--) {
                if (op == 0x25) {
                    if (sim_fread (buf, 1, SECTOR, u->fileref) != SECTOR)
                        err = 1;
                    else if (data (&t, buf, SECTOR, 1) != SECTOR)
                        break;
                }
                else if (data (&t, buf, SECTOR, 0) != SECTOR || sim_fwrite (buf, 1, SECTOR, u->fileref) != SECTOR)
                    err = 1;
            }
        }
    }
    else
        err = 1;
    done = t.total;
    h[4] = (uint8) done;
    h[5] = (uint8) (done >> 8);
    h[6] = (uint8) (done >> 16);
    h[7] = (uint8) (done >> 24);
    m63f09_comp_dma_wr (M63F09_IOM_PCIE, (((t_uint64) s->clbu << 32) | s->clb) + 4, h + 4, 4);
    if (err) {                                          /* ERR in the task file, the port waits */
        s->tfd = 0x0451;
        s->is |= 1u << 30;
    }
    else {
        s->tfd = 0x50;
        s->ci &= ~1u;
        s->is |= 1;
    }
}

static t_stat ahci_svc (UNIT *uptr)
{
    int p = (int) (uptr - ahci_unit);

    if ((ap[p].cmd & 1) && (ap[p].ci & 1) && bus_master && present (p) && !(ap[p].tfd & 1))
        command (p);
    return SCPE_OK;
}

void m63f09_ahci_reset (void)
{
    int p;

    ghc = 0x80000000u;                                  /* AE */
    for (p = 0; p < PORTS; p++) {
        memset (&ap[p], 0, sizeof (ap[p]));
        ap[p].tfd = 0x50;
        ap[p].attention = 1;
        sim_cancel (&ahci_unit[p]);
    }
}

void m63f09_ahci_master (int on)
{
    bus_master = on;
}

static uint32 reg_rd (uint32 r)
{
    switch (r) {
    case 0x00: return 0x40141F00u | (PORTS - 1);        /* 64 bits, SATA 3, 32 slots */
    case 0x04: return ghc;
    case 0x0C: return (1u << PORTS) - 1;
    case 0x10: return 0x00010301u;
    }
    if (r >= 0x100 && r < 0x100 + 0x80 * PORTS) {
        int p = (int) ((r - 0x100) / 0x80);
        AHCI_PORT *s = &ap[p];

        switch (r & 0x7F) {
        case 0x00: return s->clb;
        case 0x04: return s->clbu;
        case 0x08: return s->fb;
        case 0x0C: return s->fbu;
        case 0x10: return s->is;
        case 0x14: return s->ie;
        case 0x18: return s->cmd | ((s->cmd & 1) << 15) | ((s->cmd & 0x10) << 10);  /* CR follows ST, FR follows FRE */
        case 0x20: return s->tfd;
        case 0x24: return !present (p) ? 0xFFFFFFFFu : optical (p) ? SIG_ATAPI : SIG_ATA;
        case 0x28: return present (p) ? 0x133 : 0;
        case 0x30: return s->serr;
        case 0x38: return s->ci;
        }
    }
    return 0;
}

/* One byte of ABAR : a byte of a register of 32 bits, little-endian */
void m63f09_ahci_access (uint32 off, uint8 *val, int wr)
{
    uint32 r = off & ~3u, shift = 8 * (off & 3), old = reg_rd (r), mask = 0xFFu << shift;
    uint32 v;

    if (!wr) {
        *val = (uint8) (old >> shift);
        return;
    }
    v = (uint32) *val << shift;
    if (r == 0x04) {
        if (v & 1)                                      /* HR */
            m63f09_ahci_reset ();
        else
            ghc = ((ghc & ~mask) | v) | 0x80000000u;
    }
    else if (r >= 0x100 && r < 0x100 + 0x80 * PORTS) {
        int p = (int) ((r - 0x100) / 0x80);
        AHCI_PORT *s = &ap[p];

        switch (r & 0x7F) {
        case 0x00: s->clb = ((s->clb & ~mask) | v) & ~0x3FFu; break;
        case 0x04: s->clbu = (s->clbu & ~mask) | v; break;
        case 0x08: s->fb = ((s->fb & ~mask) | v) & ~0xFFu; break;
        case 0x0C: s->fbu = (s->fbu & ~mask) | v; break;
        case 0x10: s->is &= ~v; break;
        case 0x14: s->ie = (s->ie & ~mask) | v; break;
        case 0x18:
            s->cmd = ((s->cmd & ~mask) | v) & 0x11;
            if (!(s->cmd & 1)) {                        /* stopped : the commands are forgotten */
                s->ci = 0;
                s->tfd = 0x50;
            }
            break;
        case 0x30: s->serr &= ~v; break;
        case 0x38:
            if (s->cmd & 1) {
                s->ci |= v;
                if (!sim_is_active (&ahci_unit[p]))
                    sim_activate (&ahci_unit[p], (int32) (20.0e-6 * (double) m63f09_cpu_hz) + 1);
            }
            break;
        }
    }
}

static t_stat ahci_attach (UNIT *uptr, CONST char *cptr)
{
    t_stat r = attach_unit (uptr, cptr);

    ap[uptr - ahci_unit].attention = 1;
    return r;
}

static t_stat ahci_dev_reset (DEVICE *dptr)
{
    return SCPE_OK;                                     /* the card is reset by the PCIe */
}

static MTAB ahci_mod[] = {
    { UNIT_CDROM, UNIT_CDROM, "optical drive", "CDROM", NULL, NULL, NULL, "The port has a CD drive" },
    { UNIT_CDROM, 0, NULL, "DISK", NULL, NULL, NULL, "The port has a disk (default)" },
    { 0 }
};

static REG ahci_reg[] = {
    { NULL }
};

static const char *ahci_description (DEVICE *dptr)
{
    return "AHCI SATA card under the PCIe";
}

DEVICE ahci_dev = {
    "AHCI", ahci_unit, ahci_reg, ahci_mod,
    PORTS, 16, 32, 1, 16, 8,
    NULL, NULL, &ahci_dev_reset, NULL, &ahci_attach, NULL,
    NULL, DEV_DEBUG, 0, NULL, NULL, NULL, NULL, NULL, NULL, &ahci_description
};
