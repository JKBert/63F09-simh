/* m63f09_sata.c: the four SATA hosts 63F98 of the companion FPGA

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

   Source: the VHDL of the companion (63F98.vhd) and SATA.md (sections 8 and 18).  Ports 0 to 3 in the slots 0, 4, 5 and 6 of
   the companion.  ATTACH SATAn <file> : a disk of that raw image (sectors of 512 bytes), link up at 6 Gbit/s ; DETACH pulls it.
   Modelled : the registers, the commands by the registers (READ and WRITE NCQ, IDENTIFY, FLUSH, TRIM, READ LOG EXT, their
   errors), the ring of descriptors with its lists of buffers, the coalescing, the loss of the link, the counters.
   Simplified : the commands end one after the other in the order they are given (a disk may end them in any order), so the depth
   of the ring is not seen ; no time out, no error of the link, no retry.
*/

#include <stdlib.h>
#include <string.h>
#include "m63f09_defs.h"

#define ID_63F98        0x63F98001u
#define NPORTS          4
#define SECTOR          512
#define CHUNK           (128 * SECTOR)
#define QMAX            33

#define IRQ_DONE        0x01
#define IRQ_NQ          0x02
#define IRQ_ERR         0x04
#define IRQ_ABORT       0x08
#define IRQ_REJECT      0x10
#define IRQ_RING        0x20
#define IRQ_LINK        0x40

enum { OP_READ, OP_WRITE, OP_IDENTIFY, OP_FLUSH, OP_TRIM, OP_LOG };

typedef struct {
    uint32 op, tag, count;
    t_uint64 lba, addr;
} CMD;

typedef struct {
    uint32 ctrl, irq_st, irq_en;
    uint32 sactive, done_t, abort_t, nq_st, errf;
    uint32 c_op, c_lba_lo, c_lba_hi, c_count, c_addr, c_addr_hi;
    uint32 pending, n_cmd, n_done, n_err;
    uint32 base_lo, base_hi, size, head, tail, ring, tmo, coal, halted, coal_n;
    uint32 link, down;                  /* down : a COMRESET in progress */
    uint32 log_tag, log_err;
    CMD q[QMAX];
    int nq;                             /* commands of the registers not yet done */
} PORT;

extern DEVICE sata_dev;
static UNIT sata_unit[3 * NPORTS];      /* the disks (and their commands), the coalescing, the links */
static PORT port[NPORTS];
static uint8 buf[CHUNK];

static int32 cycles (double ns)
{
    double c = ns * (double) m63f09_cpu_hz / 1.0e9;

    return c < 1.0 ? 1 : (int32) (c + 0.5);
}

static int attached (int p)
{
    return (sata_unit[p].flags & UNIT_ATT) != 0;
}

static t_uint64 sectors (int p)
{
    return attached (p) ? sim_fsize_ex (sata_unit[p].fileref) / SECTOR : 0;
}

static void sata_irq (int p)
{
    m63f09_comp_irq (p, (port[p].irq_st & port[p].irq_en) != 0);
}

static void event (int p, uint32 bits)
{
    port[p].irq_st |= bits;
    sata_irq (p);
}

/* ---------------------------------------------------------------- the commands on the disk, 0 or the ATA error */

static uint32 transfer (int p, int wr, t_uint64 lba, uint32 n, t_uint64 addr)
{
    UNIT *u = &sata_unit[p];
    uint32 left;

    if (lba + n > sectors (p))
        return 0x10;                                    /* IDNF */
    if (wr && (u->flags & UNIT_RO))
        return 0x04;
    if (sim_fseeko (u->fileref, (t_offset) (lba * SECTOR), SEEK_SET))
        return 0x40;
    for (left = n * SECTOR; left; ) {
        uint32 l = left > CHUNK ? CHUNK : left;

        if (wr) {
            m63f09_comp_dma_rd (addr, buf, l);
            if (sim_fwrite (buf, 1, l, u->fileref) != l)
                return 0x40;
        }
        else {
            if (sim_fread (buf, 1, l, u->fileref) != l)
                return 0x40;
            m63f09_comp_dma_wr (addr, buf, l);
        }
        addr += l;
        left -= l;
    }
    return 0;
}

static void le16 (uint32 word, uint32 v)                /* a word of the data of IDENTIFY */
{
    buf[2 * word] = (uint8) v;
    buf[2 * word + 1] = (uint8) (v >> 8);
}

static void id_string (uint32 word, uint32 words, const char *s)
{
    uint32 i;

    for (i = 0; i < 2 * words; i++)
        buf[2 * word + (i ^ 1)] = *s ? (uint8) *s++ : ' ';
}

static void identify (int p, t_uint64 addr)
{
    t_uint64 n = sectors (p);
    char serial[16];
    uint32 i;

    memset (buf, 0, SECTOR);
    snprintf (serial, sizeof (serial), "SIMH%d", p);
    le16 (0, 0x0040);
    id_string (10, 10, serial);
    id_string (23, 4, "1.0");
    id_string (27, 20, "SIMH 63F09 DISK");
    le16 (49, 0x0300);
    le16 (60, (uint32) (n > 0x0FFFFFFF ? 0x0FFFFFFF : n));
    le16 (61, (uint32) ((n > 0x0FFFFFFF ? 0x0FFFFFFF : n) >> 16));
    le16 (75, 31);                                      /* queue of 32 */
    le16 (76, 0x010E);                                  /* NCQ, 1.5 3 6 Gbit/s */
    le16 (83, 0x7400);                                  /* LBA48, FLUSH CACHE EXT */
    le16 (86, 0x3400);
    for (i = 0; i < 4; i++)
        le16 (100 + i, (uint32) (n >> (16 * i)));
    le16 (105, 8);                                      /* blocks of ranges of TRIM */
    le16 (169, 1);                                      /* TRIM */
    m63f09_comp_dma_wr (addr, buf, SECTOR);
}

/* TRIM : ranges of 8 bytes, little-endian (LBA 48 bits, count 16 bits), in n blocks of 512 bytes ; the sectors read 0 after */
static uint32 trim (int p, uint32 n, t_uint64 addr)
{
    static const uint8 zero[SECTOR] = { 0 };
    uint32 b, i, k, err = 0;

    for (b = 0; b < n && !err; b++) {
        uint8 r[SECTOR];

        m63f09_comp_dma_rd (addr + (t_uint64) b * SECTOR, r, SECTOR);
        for (i = 0; i < SECTOR && !err; i += 8) {
            t_uint64 lba = 0;
            uint32 cnt = r[i + 6] | ((uint32) r[i + 7] << 8);

            for (k = 0; k < 6; k++)
                lba |= (t_uint64) r[i + k] << (8 * k);
            if (!cnt)
                continue;
            if (lba + cnt > sectors (p))
                err = 0x10;
            else if (sata_unit[p].flags & UNIT_RO)
                err = 0x04;
            else {
                sim_fseeko (sata_unit[p].fileref, (t_offset) (lba * SECTOR), SEEK_SET);
                for (k = 0; k < cnt; k++)
                    sim_fwrite (zero, 1, SECTOR, sata_unit[p].fileref);
            }
        }
    }
    return err;
}

static void kick (int p);

/* ---------------------------------------------------------------- the interface by the registers */

/* The command that waits is taken when the rules of the queue allow it */
static void accept (int p)
{
    PORT *s = &port[p];
    uint32 op = s->c_op & 7, tag = (s->c_op >> 8) & 31;
    int ncq = op <= OP_WRITE, i, nqact = 0;
    CMD *c;

    if (!s->pending || !s->link || (s->ring & 1) || (s->ctrl & 1) || s->nq >= QMAX)
        return;
    for (i = 0; i < s->nq; i++)
        if (s->q[i].op > OP_WRITE)
            nqact = 1;
    if (nqact || (ncq && (s->errf || ((s->sactive >> tag) & 1))) || (!ncq && s->sactive && !s->errf))
        return;
    c = &s->q[s->nq++];
    c->op = op > OP_LOG ? OP_LOG : op;
    c->tag = tag;
    c->lba = ((t_uint64) (s->c_lba_hi & 0xFFFF) << 32) | s->c_lba_lo;
    c->count = s->c_count & 0xFFFF;
    c->addr = (((t_uint64) (s->c_addr_hi & 0xF) << 32) | s->c_addr) & 0xFFFFFFFFCULL;
    if (ncq)
        s->sactive |= 1u << tag;
    s->pending = 0;
    s->n_cmd++;
    kick (p);
}

static void reg_command (int p)
{
    PORT *s = &port[p];
    CMD c = s->q[0];
    uint32 err = 0, n = c.count ? c.count : 65536;

    memmove (s->q, s->q + 1, (size_t) (--s->nq) * sizeof (CMD));
    if (c.op <= OP_WRITE) {
        err = transfer (p, c.op == OP_WRITE, c.lba, n, c.addr);
        if (err) {                                      /* the queue stops, the disk drops all : READ LOG EXT says which */
            s->errf = 1;
            s->n_err++;
            s->log_tag = c.tag;
            s->log_err = err;
            s->nq = 0;
            event (p, IRQ_ERR);
        }
        else {
            s->sactive &= ~(1u << c.tag);
            s->done_t |= 1u << c.tag;
            s->n_done++;
            event (p, IRQ_DONE);
        }
    }
    else {
        if (c.op == OP_IDENTIFY)
            identify (p, c.addr);
        else if (c.op == OP_TRIM)
            err = trim (p, c.count, c.addr);
        else if (c.op == OP_FLUSH)
            fflush (sata_unit[p].fileref);
        else {                                          /* the log of the errors (page $10) */
            uint32 i, sum = 0;

            memset (buf, 0, SECTOR);
            buf[0] = s->errf ? (uint8) s->log_tag : 0x80;
            buf[2] = 0x41;
            buf[3] = (uint8) s->log_err;
            for (i = 0; i < SECTOR - 1; i++)
                sum += buf[i];
            buf[SECTOR - 1] = (uint8) (0x100 - (sum & 0xFF));
            m63f09_comp_dma_wr (c.addr, buf, SECTOR);
            if (s->errf) {
                s->abort_t |= s->sactive;
                s->sactive = 0;
                s->errf = 0;
                event (p, IRQ_ABORT);
            }
        }
        s->nq_st = err ? (err << 8) | 0x51 : 0x50;
        event (p, IRQ_NQ);
    }
    accept (p);
}

/* ---------------------------------------------------------------- the ring */

static uint32 be32 (const uint8 *q)
{
    return ((uint32) q[0] << 24) | ((uint32) q[1] << 16) | ((uint32) q[2] << 8) | q[3];
}

static int ring_work (int p)
{
    PORT *s = &port[p];

    return (s->ring & 1) && !s->halted && s->link && !(s->ctrl & 1) && s->tail != s->head;
}

/* A list of nl buffers : 0 when it is not the size of the command ; then the transfer, buffer after buffer */
static int list_ok (t_uint64 list, uint32 nl, t_uint64 bytes)
{
    t_uint64 sum = 0;
    uint32 i;
    uint8 e[16];

    for (i = 0; i < nl; i++) {
        m63f09_comp_dma_rd (list + 16 * (t_uint64) i, e, 16);
        if ((be32 (e + 4) & 3) || (be32 (e + 8) & 3) || !be32 (e + 8))
            return 0;
        sum += be32 (e + 8);
    }
    return sum == bytes;
}

static uint32 list_transfer (int p, int wr, t_uint64 lba, uint32 n, t_uint64 list, uint32 nl)
{
    UNIT *u = &sata_unit[p];
    uint32 i;
    uint8 e[16];

    if (lba + n > sectors (p))
        return 0x10;
    if (wr && (u->flags & UNIT_RO))
        return 0x04;
    sim_fseeko (u->fileref, (t_offset) (lba * SECTOR), SEEK_SET);
    for (i = 0; i < nl; i++) {
        t_uint64 addr;
        uint32 left;

        m63f09_comp_dma_rd (list + 16 * (t_uint64) i, e, 16);
        addr = ((t_uint64) (be32 (e) & 0xF) << 32) | be32 (e + 4);
        for (left = be32 (e + 8); left; ) {
            uint32 l = left > CHUNK ? CHUNK : left;

            if (wr) {
                m63f09_comp_dma_rd (addr, buf, l);
                if (sim_fwrite (buf, 1, l, u->fileref) != l)
                    return 0x40;
            }
            else {
                if (sim_fread (buf, 1, l, u->fileref) != l)
                    return 0x40;
                m63f09_comp_dma_wr (addr, buf, l);
            }
            addr += l;
            left -= l;
        }
    }
    return 0;
}

/* The descriptor at the tail : its command, its status, the tail */
static void ring_command (int p)
{
    PORT *s = &port[p];
    t_uint64 at = ((((t_uint64) (s->base_hi & 0xF) << 32) | s->base_lo) + 32 * (t_uint64) s->tail) & 0xFFFFFFFFFULL, lba, addr;
    uint8 d[32], st[8];
    uint32 op, flags, n, nl, code = 0, ata = 0x5000, err = 0, bytes = 0;

    m63f09_comp_dma_rd (at, d, 24);
    op = d[0];
    flags = d[1];
    lba = ((t_uint64) (be32 (d) & 0xFFFF) << 32) | be32 (d + 4);
    n = ((uint32) d[8] << 8) | d[9];
    nl = ((uint32) d[10] << 8) | d[11];
    addr = ((t_uint64) (be32 (d + 16) & 0xF) << 32) | be32 (d + 20);
    if (!n)
        n = 65536;
    if (op > OP_TRIM || (addr & 3) || ((flags & 1) && (op > OP_WRITE || nl == 0 || nl > 256)) ||
        ((flags & 1) && !list_ok (addr, nl, (t_uint64) n * SECTOR)))
        code = 3;
    else if (op <= OP_WRITE) {
        err = (flags & 1) ? list_transfer (p, op == OP_WRITE, lba, n, addr, nl) : transfer (p, op == OP_WRITE, lba, n, addr);
        if (err) {                                      /* the hardware reads the log itself : the queue goes on */
            s->n_err++;
            s->abort_t |= 1;
            event (p, IRQ_ERR | IRQ_ABORT);
        }
        else {
            bytes = n * SECTOR;
            s->done_t |= 1;
            s->n_done++;
            event (p, IRQ_DONE);
        }
    }
    else {
        if (op == OP_IDENTIFY)
            identify (p, addr);
        else if (op == OP_TRIM)
            err = trim (p, (((uint32) d[8] << 8) | d[9]), addr);
        else
            fflush (sata_unit[p].fileref);
        s->nq_st = err ? (err << 8) | 0x51 : 0x50;
        event (p, IRQ_NQ);
    }
    if (err) {
        code = 1;
        ata = ((op <= OP_WRITE ? 0x41u : 0x51u) << 8) | err;
    }
    else if (code)
        ata = 0;
    st[0] = 0x80;
    st[1] = (uint8) code;
    st[2] = (uint8) (ata >> 8);
    st[3] = (uint8) ata;
    st[4] = (uint8) (bytes >> 24);
    st[5] = (uint8) (bytes >> 16);
    st[6] = (uint8) (bytes >> 8);
    st[7] = (uint8) bytes;
    m63f09_comp_dma_wr (at + 24, st, 8);
    s->tail = (s->tail + 1 >= s->size) ? 0 : s->tail + 1;
    s->coal_n++;                                        /* the coalescing : N ends or T us after the first */
    if ((s->coal & 0xFF) <= 1 || s->coal_n >= (s->coal & 0xFF)) {
        s->coal_n = 0;
        sim_cancel (&sata_unit[NPORTS + p]);
        event (p, IRQ_RING);
    }
    else if (!sim_is_active (&sata_unit[NPORTS + p]))
        sim_activate (&sata_unit[NPORTS + p], cycles (((s->coal >> 16) ? (s->coal >> 16) : 1) * 1000.0));
}

/* ---------------------------------------------------------------- time, link */

static void kick (int p)
{
    PORT *s = &port[p];
    uint32 n = 0;

    if (sim_is_active (&sata_unit[p]) || !(s->nq || ring_work (p)))
        return;
    if (s->nq && s->q[0].op <= OP_WRITE)
        n = s->q[0].count ? s->q[0].count : 65536;
    else if (!s->nq) {
        uint8 c[2];

        m63f09_comp_dma_rd (((((t_uint64) (s->base_hi & 0xF) << 32) | s->base_lo) + 32 * (t_uint64) s->tail + 8) & 0xFFFFFFFFFULL,
                            c, 2);
        n = ((uint32) c[0] << 8) | c[1];
    }
    sim_activate (&sata_unit[p], cycles (20000.0 + (double) n * SECTOR / 0.55));
}

static t_stat disk_svc (UNIT *uptr)
{
    int p = (int) (uptr - sata_unit);

    if (port[p].link && !(port[p].ctrl & 1)) {
        if (port[p].nq)
            reg_command (p);
        else if (ring_work (p))
            ring_command (p);
    }
    kick (p);
    return SCPE_OK;
}

static t_stat coal_svc (UNIT *uptr)
{
    int p = (int) (uptr - sata_unit) - NPORTS;

    port[p].coal_n = 0;
    event (p, IRQ_RING);
    return SCPE_OK;
}

/* The commands in progress are lost : the core is held in reset */
static void drop (int p)
{
    PORT *s = &port[p];

    sim_cancel (&sata_unit[p]);
    s->nq = 0;
    s->pending = 0;
    s->sactive = 0;
    s->errf = 0;
}

static void link_set (int p, uint32 up)
{
    PORT *s = &port[p];

    if (up == s->link)
        return;
    s->link = up;
    if (!up) {
        drop (p);
        if (s->ring & 1)
            s->halted = 1;
    }
    if (s->ring & 1)
        event (p, IRQ_LINK);
    if (up)
        kick (p);
}

static void link_update (int p)
{
    link_set (p, attached (p) && (port[p].ctrl & 0x80) && !port[p].down);
}

static t_stat link_svc (UNIT *uptr)
{
    int p = (int) (uptr - sata_unit) - 2 * NPORTS;

    port[p].down = 0;
    link_update (p);
    return SCPE_OK;
}

/* ---------------------------------------------------------------- registers */

static uint32 port_rd (int p, int reg)
{
    PORT *s = &port[p];

    switch (reg) {
    case 0x00: return ID_63F98;
    case 0x01: return s->ctrl;
    case 0x02: return ((uint32) (s->nq != 0 || s->sactive != 0)) | (s->errf << 1) | (s->pending << 2) |
                      (s->link ? 0x68u : 0);             /* BUSY, ERR, PENDING, LINK_UP, 6 Gbit/s, device */
    case 0x03: return s->irq_st;
    case 0x04: return s->irq_en;
    case 0x05: return s->sactive;
    case 0x06: return s->done_t;
    case 0x07: return s->abort_t;
    case 0x08: return s->nq_st;
    case 0x10: return s->c_op;
    case 0x11: return s->c_lba_lo;
    case 0x12: return s->c_lba_hi;
    case 0x13: return s->c_count;
    case 0x14: return s->c_addr;
    case 0x16: return s->c_addr_hi;
    case 0x18: return s->base_lo;
    case 0x19: return s->base_hi;
    case 0x1A: return s->size;
    case 0x1B: return s->head;
    case 0x1C: return s->tail;
    case 0x1D: return (s->halted << 31) | (s->ring & 0x7FFFFFFF);
    case 0x1E: return s->tmo;
    case 0x1F: return s->coal;
    case 0x20: return s->n_cmd;
    case 0x21: return s->n_done;
    case 0x22: return s->n_err;
    default: return 0;
    }
}

static void port_wr (int p, int reg, uint32 v)
{
    PORT *s = &port[p];

    switch (reg) {
    case 0x01:
        s->ctrl = v & 0xE1;
        if (v & 2)
            s->pending = 0;
        if (v & 1)
            drop (p);
        if ((v & 0x10) && s->link) {                     /* COMRESET : the link goes down and comes back */
            s->down = 1;
            sim_activate_abs (&sata_unit[2 * NPORTS + p], cycles (1000000.0));
        }
        link_update (p);
        accept (p);
        kick (p);
        break;
    case 0x03: s->irq_st &= ~v; sata_irq (p); break;
    case 0x04: s->irq_en = v & 0x7F; sata_irq (p); break;
    case 0x06: s->done_t &= ~v; break;
    case 0x07: s->abort_t &= ~v; break;
    case 0x10: s->c_op = v; break;
    case 0x11: s->c_lba_lo = v; break;
    case 0x12: s->c_lba_hi = v; break;
    case 0x13: s->c_count = v; break;
    case 0x14: s->c_addr = v; break;
    case 0x16: s->c_addr_hi = v & 0xF; break;
    case 0x15:
        if (s->pending)
            event (p, IRQ_REJECT);
        else {
            s->pending = 1;
            accept (p);
        }
        break;
    case 0x18: s->base_lo = v & ~31u; break;
    case 0x19: s->base_hi = v & 0xF; break;
    case 0x1A: s->size = v & 0x7FF; break;
    case 0x1B: s->head = v & 0x7FF; kick (p); break;
    case 0x1D:
        s->ring = v & 0x000F3F01;
        if (!(v & 1)) {                                 /* off : the indices come back to zero */
            sim_cancel (&sata_unit[NPORTS + p]);
            s->tail = 0;
            s->halted = 0;
            s->coal_n = 0;
            accept (p);
        }
        kick (p);
        break;
    case 0x1E: s->tmo = v & 0xFFFF; break;
    case 0x1F: s->coal = v; break;
    default: break;
    }
}

static void port_reset (int p)
{
    PORT *s = &port[p];

    sim_cancel (&sata_unit[p]);
    sim_cancel (&sata_unit[NPORTS + p]);
    sim_cancel (&sata_unit[2 * NPORTS + p]);
    memset (s, 0, sizeof (*s));
    s->ctrl = 0xC0;
    s->ring = 0x00012000;
    s->tmo = 0x0000781E;
    s->link = attached (p);
    m63f09_comp_irq (p, 0);
}

#define PORT_OPS(p) \
    static uint32 rd##p (int reg, int hi) { return port_rd (p, reg); } \
    static void wr##p (int reg, int hi, uint32 v) { port_wr (p, reg, v); } \
    static void rst##p (void) { port_reset (p); }

PORT_OPS (0)
PORT_OPS (1)
PORT_OPS (2)
PORT_OPS (3)

static const m63f09_comp_slot_t sata_slot[NPORTS] = {
    { rd0, wr0, rst0, 0 }, { rd1, wr1, rst1, 0 }, { rd2, wr2, rst2, 0 }, { rd3, wr3, rst3, 0 }
};

static t_stat sata_reset (DEVICE *dptr)
{
    int p;

    for (p = 0; p < NPORTS; p++) {
        m63f09_comp_slot (p ? 3 + p : 0, &sata_slot[p]);
        port_reset (p);
    }
    return SCPE_OK;
}

/* ---------------------------------------------------------------- SCP */

static t_stat sata_attach (UNIT *uptr, CONST char *cptr)
{
    int p = (int) (uptr - sata_unit);
    t_stat r;

    if (p >= NPORTS)
        return SCPE_NOATT;
    r = attach_unit (uptr, cptr);
    if (r == SCPE_OK)
        link_update (p);
    return r;
}

static t_stat sata_detach (UNIT *uptr)
{
    int p = (int) (uptr - sata_unit);
    t_stat r;

    if (p >= NPORTS || !(uptr->flags & UNIT_ATT))
        return SCPE_OK;
    r = detach_unit (uptr);
    link_update (p);
    return r;
}

#define DISK    { UDATA (&disk_svc, UNIT_ATTABLE | UNIT_ROABLE, 0) }
#define COAL    { UDATA (&coal_svc, UNIT_DIS, 0) }
#define LINK    { UDATA (&link_svc, UNIT_DIS, 0) }

static UNIT sata_unit[3 * NPORTS] = { DISK, DISK, DISK, DISK, COAL, COAL, COAL, COAL, LINK, LINK, LINK, LINK };

static REG sata_reg[] = {
    { NULL }
};

static const char *sata_description (DEVICE *dptr)
{
    return "SATA hosts 63F98 of the companion";
}

DEVICE sata_dev = {
    "SATA", sata_unit, sata_reg, NULL,
    3 * NPORTS, 16, 32, 1, 16, 8,
    NULL, NULL, &sata_reset, NULL, &sata_attach, &sata_detach,
    NULL, DEV_DEBUG, 0, NULL, NULL, NULL, NULL, NULL, NULL, &sata_description
};
